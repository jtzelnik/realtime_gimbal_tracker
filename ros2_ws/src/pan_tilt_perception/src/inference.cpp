#include "inference.hpp"

#include <NvInfer.h>             // TensorRT
#include <cuda_runtime_api.h>    // cudaMalloc / cudaMemcpy
#include <nvtx3/nvToolsExt.h>

#include <fstream> //std::ios::binary, std::ios::ate
#include <vector> //std::vector
#include <iostream> //std::cerr
#include <stdexcept> // exceptions
#include <memory> // unique_pointer

    //  Custom Deleter for RAII on Host-Pinned memory 
void perception::CudaHostDeleter::operator()(float* ptr) const noexcept {
    cudaFreeHost(ptr);
}

//  Custom Deleter for RAII on GPU buffer pointers
void perception::CudaDeleter::operator()(void* ptr) const noexcept {
    cudaFree(ptr);
}

// TensorRT requires a logger. Print warnings and errors only.
void perception::Logger::log(Severity s, const char* msg) noexcept{
    if (s <= Severity::kWARNING) std::cerr << "[TRT] " << msg << "\n";
}

perception::Inference::Inference(const char* enginePath, perception::FrameBuffer (&buffers)[2])
{
    loadEngine(enginePath);
    allocateMemory(buffers);
    createGraph();
}

void perception::Inference::loadEngine(const char* enginePath)
{
    // ---------------------------------------------------------------- 1. load engine
    // The .engine is compiled for THIS GPU and THIS TensorRT version (11.5).
        // create stream buffer object pointing to serialized tensorRT engine
        // ate positions the stream at the end of the file
    std::ifstream engineFile(enginePath, std::ios::binary | std::ios::ate);
        // make sure buffer properly established
    if (!engineFile) throw std::runtime_error(std::string("Cannot open file: ") + enginePath);

        // get the size of the file from the position of the last byte
    const auto fsize = engineFile.tellg();
    if (fsize <= 0) throw std::runtime_error(std::string("File empty: ") + enginePath);

        // initialize the vector to the size of the engine file
    std::vector<char> engineData(fsize);

        // set the stream to the beggining of the file
    engineFile.seekg(0, std::ios::beg);

        // read fsize bytes into the vector's data buffer
    if (!engineFile.read(engineData.data(), fsize)) throw std::runtime_error(std::string("Error reading file: ") + enginePath);

        // create a unique pointer to a runtime object interface (IRuntime is the interface for TensorRT runtime)
            // construct inference runtime object which logs to nvinfer::ILogger::Logger
            // interact with the runtime object via IRuntime interface
    runtime_.reset(nvinfer1::createInferRuntime(logger_));

        // create a pointer to a CUDA inference engine interface
            // deserialize the cuda engine through the runtime inference object 
                // Holds weights, in/out specifications, selected tactics, execution structure.
    engine_.reset(runtime_->deserializeCudaEngine(engineData.data(), engineData.size()));
    if (!engine_) throw std::runtime_error(std::string("Engine load failed: ") + enginePath);

        // create an Execution context
            // created from CUDA inference engine interface
                // stores mutable state and interface required to execute the network
                // intermediate activations, runtime tensor dimensions, tensor memory addresses, execution-specific state.
                // can have multiple contexts from the same engine
    context_.reset(engine_->createExecutionContext());
}

void perception::Inference::allocateMemory(perception::FrameBuffer(&buffers)[2]){
    // ---------------------------------------------------------------- 2. find tensors
    // A YOLOv5 engine has 1 input  ("images",  1x3x640x640  float)
    //                 and 1 output ("output0", 1x25200x85   float).
    // We look the names up instead of hard-coding them.
    const char* inName = nullptr;
    const char* outName = nullptr;
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
        const char* n = engine_->getIOTensorName(i);
        if (engine_->getTensorIOMode(n) == nvinfer1::TensorIOMode::kINPUT) inName = n;
        else if (!outName) outName = n;
        if (engine_->getTensorDataType(n) != nvinfer1::DataType::kFLOAT) throw std::runtime_error(std::string("tensor ") + n + " is not FP32; this simple version expects FP32 I/O");

    }
    nvinfer1::Dims inDims  = engine_->getTensorShape(inName);    // [1,3,640,640]
    nvinfer1::Dims outDims = engine_->getTensorShape(outName);   // [1,25200,85]
    netInBatch_ = int(inDims.d[0]);
    netInChannels_ = int(inDims.d[1]);
    netInH_ = int(inDims.d[2]);
    netInW_ = int(inDims.d[3]);
    netOutCandidates_ = int(outDims.d[1]);     // 25200 candidate boxes
    netOutPredictions_ = int(outDims.d[2]);     // 85 = cx,cy,w,h, objectness, 80 class scores
    std::cout << "input " << inName << " " << netInW_ << "x" << netInH_ << ", output " << outName << " " << netOutCandidates_ << "x" << netOutPredictions_ << "\n";

    // ---------------------------------------------------------------- 3. GPU memory
    //  Calculate memory requirements
        //  Only need to allocate memory for data exchange with the inference engine (input & output)
        //  cast to 8 bytes to avoid overflow
    inBytes_  = size_t(3) * netInH_ * netInW_ * sizeof(float);
    outBytes_ = size_t(netOutCandidates_) * netOutPredictions_ * sizeof(float);

    //  Declare memory pointers
    void* dIn{nullptr};
    void* dOut{nullptr};
    
    //  Allocate GPU memory
        // Allocate CUDA device buffers backed by the Jetson's shared physical DRAM.
        // These allocations are not directly dereferenceable by ordinary CPU code.
    if (cudaMalloc(&dIn, inBytes_) != cudaSuccess) throw std::runtime_error("Input allocation failed.");
    // When input goes out of scope, its destructor invokes
    // the CudaDeleter object's operator() on the managed pointer.
    deviceInputPtr_.reset(dIn);
    // ownership has been transferred to input. clear dIn to avoid accidental use or double freeing
    dIn = nullptr;

    if (cudaMalloc(&dOut, outBytes_) != cudaSuccess) throw std::runtime_error("Output allocation failed.");
    deviceOutputPtr_.reset(dOut);
    dOut = nullptr;
    
    // associate input/output tensors with allocated GPU buffers
    context_->setTensorAddress(inName, deviceInputPtr_.get());
    context_->setTensorAddress(outName, deviceOutputPtr_.get());

    //  Instantiate stream handle (CUDA type)
        //  CUDA stream represents and ordered squence of operations submitted for GPU execution
        //  Create CUDA stream, store handle in stream
    cudaStreamCreate(&stream_);

    //  Allocate CPU output memory
        //  Used to retreive the output tensor from GPU buffer
    //  pagable buffer (slower) std::vector<float> out(size_t(rows) * cols);   // CPU copy of the output
    //  Pinned buffer 
    void* hOut = nullptr;
    if (cudaMallocHost(&hOut, outBytes_) != cudaSuccess) throw std::runtime_error("Pinned memory allocation failed.");
    hostOutputPtr_.reset(static_cast<float*>(hOut));
    hOut = nullptr;

    // Allocate pinned memory input
        // Two host input buffers and blobs so preprocessing can be done on the next frame while one is inferencing

    const int blobDims[4] = {netInBatch_, netInChannels_, netInH_, netInW_};

    for (int i = 0; i < 2; ++i) {
        void* hIn = nullptr;

        if (cudaMallocHost(&hIn, inBytes_) != cudaSuccess) throw std::runtime_error("Pinned input allocation failed");

        hostInputPtr_[i].reset(static_cast<float*>(hIn));

        // point the blob to the pinned host input buffer allocation
        buffers[i].blob = cv::Mat(4, blobDims, CV_32F, hostInputPtr_[i].get());
    }
}

void perception::Inference::createGraph(void){
    // ---------------------------------------------------------------- 3.5. CUDA inference graph
    cudaGraph_t graph = nullptr;

    // Initialize the input buffer for warmup
    cudaMemsetAsync(deviceInputPtr_.get(), 0, inBytes_, stream_);

    // Warm up TensorRT
    context_->enqueueV3(stream_);
    cudaStreamSynchronize(stream_);

    // Begin capturing CUDA operations
    cudaStreamBeginCapture(stream_, cudaStreamCaptureModeGlobal);

    context_->enqueueV3(stream_);

    // Finish capturing operations
    cudaStreamEndCapture(stream_, &graph);

    // Create executable graph
    cudaGraphInstantiate(&graphExec_, graph, 0);

    // Original graph is no longer needed
    cudaGraphDestroy(graph);
}

void perception::Inference::infer(const perception::FrameBuffer& buffer){
         /******************************************/       
        nvtxRangePushA("HtoD");

        // --- inference: copy in, run, copy out (all queued on one stream, in order)
        //  copy preprocessed image from host memory into allocated device input buffer
        if((cudaMemcpyAsync(deviceInputPtr_.get(), buffer.blob.ptr<float>(), inBytes_, cudaMemcpyHostToDevice, stream_))){throw std::runtime_error("Input transfer failed");};

        nvtxRangePop(); // pop HtoD
        /******************************************/
        nvtxRangePushA("Graph Launch");

        if (!graphExec_) throw std::runtime_error("CUDA graph handle is null");
        cudaError_t err = cudaGraphLaunch(graphExec_, stream_);
        if (err != cudaSuccess) throw std::runtime_error(cudaGetErrorString(err));

        nvtxRangePop(); // pop graph launch
        /******************************************/
        nvtxRangePushA("DtoH");

        //  submit the operation that copies the inference output back to CPU accessible memory
        if((cudaMemcpyAsync(hostOutputPtr_.get(), deviceOutputPtr_.get(), outBytes_, cudaMemcpyDeviceToHost, stream_))){throw std::runtime_error("Input transfer failed");};
        //  Blocks the calling CPU thread until all previously submitted operations ont he stream have completed

        nvtxRangePop(); // pop DtoH
        /******************************************/
}

void perception::Inference::destroy(){
    cudaGraphExecDestroy(graphExec_);
    cudaStreamDestroy(stream_);
}