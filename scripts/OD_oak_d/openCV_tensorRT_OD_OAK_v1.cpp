// =============================================================================
//  yolo_trt: read an MP4, run YOLOv5s through TensorRT, write an annotated MP4.
//
//  OpenCV does everything except the neural network:
//    cv::VideoCapture   reads frames
//    blobFromImage      resizes / normalizes / reorders pixels for the network
//    cv::dnn::NMSBoxes  removes duplicate boxes
//    cv::VideoWriter    writes the result
//  TensorRT only runs the network (the .engine file).
//
//  Usage:  ./yolo_trt yolov5s.engine input.mp4 output.mp4
// =============================================================================

#include <NvInfer.h>             // TensorRT
#include <cuda_runtime_api.h>    // cudaMalloc / cudaMemcpy
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <nvtx3/nvToolsExt.h>
#include <depthai/depthai.hpp>

#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>
#include <cstdint>

//  Custom Deleter for RAII on Host-Pinned memory 
struct CudaHostDeleter {
    void operator()(float* ptr) const noexcept {
        cudaFreeHost(ptr);
    }
};

//  Custom Deleter for RAII on GPU buffer pointers
struct CudaDeleter {
    void operator()(void* ptr) const noexcept {
        cudaFree(ptr);
    }
};

// TensorRT requires a logger. Print warnings and errors only.
class Logger : public nvinfer1::ILogger {
    void log(Severity s, const char* msg) noexcept override {
        if (s <= Severity::kWARNING) std::cerr << "[TRT] " << msg << "\n";
    }
};

static const char* kNames[80] = {
    "person","bicycle","car","motorcycle","airplane","bus","train","truck","boat",
    "traffic light","fire hydrant","stop sign","parking meter","bench","bird","cat",
    "dog","horse","sheep","cow","elephant","bear","zebra","giraffe","backpack",
    "umbrella","handbag","tie","suitcase","frisbee","skis","snowboard","sports ball",
    "kite","baseball bat","baseball glove","skateboard","surfboard","tennis racket",
    "bottle","wine glass","cup","fork","knife","spoon","bowl","banana","apple",
    "sandwich","orange","broccoli","carrot","hot dog","pizza","donut","cake","chair",
    "couch","potted plant","bed","dining table","toilet","tv","laptop","mouse",
    "remote","keyboard","cell phone","microwave","oven","toaster","sink",
    "refrigerator","book","clock","vase","scissors","teddy bear","hair drier",
    "toothbrush"};

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0]
                << " model.engine\n";
        return 1;
    }
    const float CONF = 0.25f;   // drop boxes below this confidence
    const float IOU  = 0.45f;   // NMS: boxes overlapping more than this are duplicates

    // ---------------------------------------------------------------- 1. load engine
    // The .engine is compiled for THIS GPU and THIS TensorRT version (11.5).
        // create stream buffer object pointing to serialized tensorRT engine
        // ate positions the stream at the end of the file
    std::ifstream engineFile(argv[1], std::ios::binary | std::ios::ate);
        // make sure buffer properly established
    if (!engineFile) {std::cerr << "cannot open file: " << argv[1] << "\n"; return 1;}
        // get the size of the file from the position of the last byte
    const auto fsize = engineFile.tellg();
    if (fsize <= 0) {std::cerr << "File empty: " << argv[1] << "\n"; return 1;}
        // initialize the vector to the size of the engine file
    std::vector<char> engineData(fsize);
        // set the stream to the beggining of the file
    engineFile.seekg(0, std::ios::beg);
        // read fsize bytes into the vector's data buffer
    if (!engineFile.read(engineData.data(), fsize)) {std::cerr << "Error reading file: " << argv[1] << "\n"; return 1;}

    Logger logger{};
        // create a unique pointer to a runtime object interface (IRuntime is the interface for TensorRT runtime)
            // construct inference runtime object which logs to nvinfer::ILogger::Logger
            // interact with the runtime object via IRuntime interface
    std::unique_ptr<nvinfer1::IRuntime> runtime(nvinfer1::createInferRuntime(logger));
        // create a pointer to a CUDA inference engine interface
            // deserialize the cuda engine through the runtime inference object 
                // Holds weights, in/out specifications, selected tactics, execution structure.
    std::unique_ptr<nvinfer1::ICudaEngine> engine(runtime->deserializeCudaEngine(engineData.data(), engineData.size()));
        // Check for error state
    if (!engine) { std::cerr << "engine load failed\n"; return 1; }
        // create an Execution context
            // created from CUDA inference engine interface
                // stores mutable state and interface required to execute the network
                // intermediate activations, runtime tensor dimensions, tensor memory addresses, execution-specific state.
                // can have multiple contexts from the same engine
    std::unique_ptr<nvinfer1::IExecutionContext> context(engine->createExecutionContext());

    // ---------------------------------------------------------------- 2. find tensors
    // A YOLOv5 engine has 1 input  ("images",  1x3x640x640  float)
    //                 and 1 output ("output0", 1x25200x85   float).
    // We look the names up instead of hard-coding them.
    const char* inName = nullptr;
    const char* outName = nullptr;
    for (int i = 0; i < engine->getNbIOTensors(); ++i) {
        const char* n = engine->getIOTensorName(i);
        if (engine->getTensorIOMode(n) == nvinfer1::TensorIOMode::kINPUT) inName = n;
        else if (!outName) outName = n;
        if (engine->getTensorDataType(n) != nvinfer1::DataType::kFLOAT) {
            std::cerr << "tensor " << n << " is not FP32; this simple version expects FP32 I/O\n";
            return 1;
        }
    }
    nvinfer1::Dims inDims  = engine->getTensorShape(inName);    // [1,3,640,640]
    nvinfer1::Dims outDims = engine->getTensorShape(outName);   // [1,25200,85]
    const int inH = int(inDims.d[2]), inW = int(inDims.d[3]);
    const int rows = int(outDims.d[1]);     // 25200 candidate boxes
    const int cols = int(outDims.d[2]);     // 85 = cx,cy,w,h, objectness, 80 class scores
    std::cout << "input " << inName << " " << inW << "x" << inH
              << ", output " << outName << " " << rows << "x" << cols << "\n";

    // ---------------------------------------------------------------- 3. GPU memory
    //  Calculate memory requirements
        //  Only need to allocate memory for data exchange with the inference engine (input & output)
        //  cast to 8 bytes to avoid overflow
    const size_t inBytes  = size_t(3) * inH * inW * sizeof(float);
    const size_t outBytes = size_t(rows) * cols * sizeof(float);

    //  Declare memory pointers
    void* dIn{nullptr};
    void* dOut{nullptr};
    
    //  Allocate GPU memory
        // Allocate CUDA device buffers backed by the Jetson's shared physical DRAM.
        // These allocations are not directly dereferenceable by ordinary CPU code.
    if (cudaMalloc(&dIn, inBytes) != cudaSuccess) {std::cerr << "Input allocation failed\n";return 1;}
    // When input goes out of scope, its destructor invokes
    // the CudaDeleter object's operator() on the managed pointer.
    std::unique_ptr<void, CudaDeleter> deviceInput(dIn);
    // ownership has been transferred to input. clear dIn to avoid accidental use or double freeing
    dIn = nullptr;

    if (cudaMalloc(&dOut, outBytes) != cudaSuccess) {std::cerr << "Output allocation failed\n";return 1;}
    std::unique_ptr<void, CudaDeleter> deviceOutput(dOut);
    dOut = nullptr;
    
    //  associate input/output tensors with allocated GPU buffers
    context->setTensorAddress(inName, deviceInput.get());
    context->setTensorAddress(outName, deviceOutput.get());

    //  Instantiate stream handle (CUDA type)
        //  CUDA stream represents and ordered squence of operations submitted for GPU execution
    cudaStream_t stream;
    //  Create CUDA stream, store handle in stream
    cudaStreamCreate(&stream);

    //  Allocate CPU output memory
        //  Used to retreive the output tensor from GPU buffer
    //  pagable buffer (slower) std::vector<float> out(size_t(rows) * cols);   // CPU copy of the output
    //  Pinned buffer 
    void* hOut = nullptr;
    if (cudaMallocHost(&hOut, outBytes) != cudaSuccess) {std::cerr << "Pinned memory allocation failed\n"; return 1;}
    std::unique_ptr<float[], CudaHostDeleter> hostOutput(static_cast<float*>(hOut));
    hOut = nullptr;

    // Allocate pinned memory input
        // Two host input buffers and blobs so preprocessing can be done on the next frame while one is inferencing
    std::unique_ptr<float[], CudaHostDeleter> hostInput[2];

    ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    cv::Mat blobs[2];
    cv::Mat frames[2];

    const int blobDims[4] = {1, 3, inH, inW};

    for (int i = 0; i < 2; ++i) {
        void* ptr = nullptr;

        if (cudaMallocHost(&ptr, inBytes) != cudaSuccess) {std::cerr << "Pinned input allocation failed\n";return 1;}

        hostInput[i].reset(static_cast<float*>(ptr));

        // point the blob to the pinned host input buffer allocation
        blobs[i] = cv::Mat(4, blobDims, CV_32F, hostInput[i].get());
    }
    ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    // ---------------------------------------------------------------- 3.5. CUDA inference graph
    cudaGraph_t graph = nullptr;
    cudaGraphExec_t graphExec = nullptr;

    // Initialize the input buffer for warmup
    cudaMemsetAsync(deviceInput.get(), 0, inBytes, stream);

    // Warm up TensorRT
    context->enqueueV3(stream);
    cudaStreamSynchronize(stream);

    // Begin capturing CUDA operations
    cudaStreamBeginCapture(stream, cudaStreamCaptureModeGlobal);

    context->enqueueV3(stream);

    // Finish capturing operations
    cudaStreamEndCapture(stream, &graph);

    // Create executable graph
    cudaGraphInstantiate(&graphExec, graph, 0);

    // Original graph is no longer needed
    cudaGraphDestroy(graph);

    // -------------------------------------------------- 4. OAK-D

    constexpr int W = 1280;
    constexpr int H = 800;
    constexpr float fps = 30.0f;

    // Create DepthAI pipeline
    dai::Pipeline pipeline;

    // Create camera nodes
    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);

    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);

    // Request monochrome camera outputs
    auto leftOut = left->requestOutput(
        {W, H},
        dai::ImgFrame::Type::RAW8,
        dai::ImgResizeMode::STRETCH,
        fps
    );

    auto rightOut = right->requestOutput(
        {W, H},
        dai::ImgFrame::Type::RAW8,
        dai::ImgResizeMode::STRETCH,
        fps
    );

    // Create stereo processing node
    auto stereo = pipeline.create<dai::node::StereoDepth>();

    leftOut->link(stereo->left);
    rightOut->link(stereo->right);

    // Configure stereo processing
    stereo->setRectification(true);
    stereo->setLeftRightCheck(false);
    stereo->setSubpixel(false);
    stereo->setExtendedDisparity(false);

    // Create host output queue
    auto leftQueue = stereo->rectifiedLeft.createOutputQueue(
        1,      // max queue depth of one
        false   // dont block when full
    );

    // Start executing the pipeline
    pipeline.start();

    // --- letterbox = resize keeping aspect ratio, pad with gray 114
    float scale = std::min(inW / float(W), inH / float(H));
    int newW = int(W * scale), newH = int(H * scale);
    int padX = (inW - newW) / 2, padY = (inH - newH) / 2;

    // ---------------------------------------------------------------- 5. frame loop
    //  matrix object to store current video frame
    cv::Mat frame;
    // counter for processed frames
    int n = 0;
    //  store the starting time of the entire processing loop
    auto start = std::chrono::steady_clock::now();
    //  read/decode next frame from VideoCapture object, return true if successful
    
    // FRAME PREPERATION LAMBDA

    cv::Mat resized, boxed, boxedBGR;

    std::int64_t sequenceNumbers[2]{};
    std::chrono::steady_clock::time_point timestamps[2];

    auto prepareFrame = [&](int slot, bool wait) -> bool {

        /******************************************/
        nvtxRangePushA(wait ? "OAK Blocking Read" : "OAK Nonblocking Read");
        /******************************************/

        auto packet = wait
            ? leftQueue->get<dai::ImgFrame>()       // block until new frame available
            : leftQueue->tryGet<dai::ImgFrame>();   // get frame if available, if not nullptr

        if (!packet) {          // if queue returned nullptr
            nvtxRangePop();     
            return false;       // nextReady = false
        }

        timestamps[slot] = packet->getTimestamp();          
        sequenceNumbers[slot] = packet->getSequenceNum();   

        frames[slot] = packet->getCvFrame();

        /******************************************/
        nvtxRangePop(); // pop OAK READ
        /******************************************/

        if (frames[slot].cols != W ||
            frames[slot].rows != H ||
            frames[slot].type() != CV_8UC1) {

            std::cerr << "Unexpected frame format\n";
            return false;
        }

        /******************************************/
        nvtxRangePushA("PREPROCESSING");
        nvtxRangePushA("Letterboxing");
        /******************************************/

        cv::resize(
            frames[slot], resized,
            cv::Size(newW, newH)
        );

        cv::copyMakeBorder(
            resized, boxed,
            padY, inH - newH - padY,
            padX, inW - newW - padX,
            cv::BORDER_CONSTANT,
            cv::Scalar(114)
        );

        /******************************************/
        nvtxRangePop(); // pop letterboxing
        nvtxRangePushA("Greyscale to BGR");
        /******************************************/

        cv::cvtColor(boxed, boxedBGR, cv::COLOR_GRAY2BGR);

        /******************************************/
        nvtxRangePop(); // pop BGR
        nvtxRangePushA("Load Input Buffer");
        /******************************************/

        cv::dnn::blobFromImage(
            boxedBGR, blobs[slot],
            1.0 / 255.0,
            cv::Size(), cv::Scalar(),
            true, false, CV_32F
        );

        /******************************************/
        nvtxRangePop(); // pop load input buffer
        nvtxRangePop(); // pop preprocessing
        /******************************************/

        return true;
    };

    int current = 0;
    bool ready = prepareFrame(current, true);

    while (ready && pipeline.isRunning()) {

        
        //  record start time of processing current frame
        auto t0 = std::chrono::steady_clock::now();

        int next = 1 - current;

        /******************************************/
        nvtxRangePushA("INFERENCE");
        nvtxRangePushA("HtoD");
        /******************************************/

        // --- inference: copy in, run, copy out (all queued on one stream, in order)
        //  copy preprocessed image from host memory into allocated device input buffer
        cudaMemcpyAsync(deviceInput.get(), blobs[current].ptr<float>(), inBytes, cudaMemcpyHostToDevice, stream);

        /******************************************/
        nvtxRangePop(); // pop HtoD
        nvtxRangePushA("Graph Launch");
        /******************************************/

        cudaGraphLaunch(graphExec, stream);

        /******************************************/
        nvtxRangePop(); // pop graph launch
        nvtxRangePushA("DtoH");
        /******************************************/

        //  submit the operation that copies the inference output back to CPU accessible memory
        cudaMemcpyAsync(hostOutput.get(), deviceOutput.get(), outBytes, cudaMemcpyDeviceToHost, stream);
        //  Blocks the calling CPU thread until all previously submitted operations ont he stream have completed
        
        /******************************************/
        nvtxRangePop(); // pop DtoH
        nvtxRangePushA("PREPARE NEXT FRAME");
        /******************************************/

        //  Prepare next frame while GPU is working
        bool nextReady = prepareFrame(next, false);

        /******************************************/
        nvtxRangePop(); // pop prepare next frame
        nvtxRangePushA("Synchronization");
        /******************************************/

        cudaStreamSynchronize(stream);   // wait until the output is actually here

        /******************************************/
        nvtxRangePop(); // pop synchronization
        nvtxRangePop(); // pop inference
        nvtxRangePushA("POSTPROCESSING");
        nvtxRangePushA("Box Extraction");
        /******************************************/

        // Reference the original CURRENT image
        cv::Mat& frame = frames[current];

        // --- postprocess: each row = cx,cy,w,h,obj,cls0..cls79 (in 640x640 pixels)
        //  bounding box coordinates and dimensions
        std::vector<cv::Rect> boxes;
        //  detection confidence scores
        std::vector<float> scores;
        //  integer identifiers of predicted classes
        std::vector<int> classIds;
        //  Iterate through network output (25,200 candidate bounding boxes)
        for (int i = 0; i < rows; ++i) {
            //  pointer to beginning of current candidate bounding box's 85 attributes
            const float* r = &hostOutput[size_t(i) * cols];
            //  reject candidate if objectness score is below confidence threshold
            if (r[4] < CONF) continue;                          // objectness too low
            // --- Find the highest-scoring class
                //  (rows, cols(classes), 32-bit float, address of first class score)
            cv::Mat clsScores(1, cols - 5, CV_32F, (void*)(r + 5));
            //  variables for location and value of largest class score
            cv::Point best; // x and y coords
            double bestScore;
            //  (search matrix, dont return min, return max, dont return min coords, return max coords)
            cv::minMaxLoc(clsScores, nullptr, &bestScore, nullptr, &best);
            //  Calculate detection confidence
            float conf = r[4] * float(bestScore);               // obj * class prob
            //  reject candidates with combined confidence below threshold
            if (conf < CONF) continue;
            // undo the letterbox to get original-frame pixels
            float x = (r[0] - r[2] / 2 - padX) / scale;
            float y = (r[1] - r[3] / 2 - padY) / scale;
            //  construct cv::Rect in boxes vector
            boxes.emplace_back(int(x), int(y), int(r[2] / scale), int(r[3] / scale));
            //  append confidence score and predicted class ID's
            scores.push_back(conf);
            classIds.push_back(best.x);
        }

        /******************************************/
        nvtxRangePop(); // pop box extraction
        nvtxRangePushA("NMS");
        /******************************************/

        // NMS: keep the best box among heavily overlapping ones.
        // (Across all classes at once, which is fine for most videos.)
        //  create a vector for indices of surviving bounding boxes
        std::vector<int> keep;
        cv::dnn::NMSBoxes(boxes, scores, CONF, IOU, keep);

        if (++n % 60 == 0) {

            double ageMs =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - timestamps[current]
                ).count();

            std::cout << "Frame: " << sequenceNumbers[current]
                    << " | Objects: " << keep.size()
                    << " | Age: " << ageMs << " ms\n";

            for (int k : keep) {
                std::cout << kNames[classIds[k]]
                        << " | Confidence: " << scores[k]
                        << " | Box: " << boxes[k]
                        << '\n';
            }
        }

        /******************************************/
        nvtxRangePop(); // pop NMS
        nvtxRangePushA("Draw Annotations");
        /******************************************/

        // --- draw 
        /*
        for (int k : keep) {
            cv::rectangle(frame, boxes[k], cv::Scalar(0, 255, 0), 2);
            std::string label = std::string(kNames[classIds[k] % 80]) + " " +
                                cv::format("%.2f", scores[k]);
            cv::putText(frame, label, boxes[k].tl() + cv::Point(0, -5),
                        cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 1);
        }
        */

        /******************************************/
        nvtxRangePop(); // pop draw annotations
        nvtxRangePop(); // pop postprocessing
        /******************************************/



        // Calculate per=frame processing time
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        cv::putText(frame, cv::format("%.1f ms  %.0f FPS", ms, 1000.0 / ms), {10, 25},
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);

        /******************************************/
        nvtxRangePushA("Video Write");
        /******************************************/

        // Write the frame
            //  passes the frame to the video encoder, which encodes and writes it to the output video
        //writer.write(frame);

        /******************************************/
        nvtxRangePop(); // pop video write
        /******************************************/

        // Advance to next frame
        if (!nextReady && pipeline.isRunning()) {
            nextReady = prepareFrame(next, true);
        }

        current = next;
        ready = nextReady;

        // increments frame counter, prints processing time every 100 frames
        if (n % 100 == 0) std::cout << n << " frames " << n << "  " << ms << " ms\n";
    }

    // Caclulate overall throughput
    //  calculate elapsed time of the entire frame-processing loop in seconds
    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    //  print number of processed frames, average overall throughput, and output filename
    std::cout << n << " frames, " << n / secs << " FPS overall\n";

    cudaStreamSynchronize(stream);
    cudaGraphExecDestroy(graphExec);
    cudaStreamDestroy(stream);
    return 0;
}