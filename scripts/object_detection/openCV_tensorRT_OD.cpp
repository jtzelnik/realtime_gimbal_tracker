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

#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>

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
    if (argc < 4) {
        std::cerr << "usage: " << argv[0] << " model.engine input.mp4 output.mp4\n";
        return 1;
    }
    const float CONF = 0.25f;   // drop boxes below this confidence
    const float IOU  = 0.45f;   // NMS: boxes overlapping more than this are duplicates

    // ---------------------------------------------------------------- 1. load engine
    // The .engine is compiled for THIS GPU and THIS TensorRT version (11.5).
    std::ifstream file(argv[1], std::ios::binary);
    if (!file) { std::cerr << "cannot open " << argv[1] << "\n"; return 1; }
    std::vector<char> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

    Logger logger;
    std::unique_ptr<nvinfer1::IRuntime> runtime(nvinfer1::createInferRuntime(logger));
    std::unique_ptr<nvinfer1::ICudaEngine> engine(runtime->deserializeCudaEngine(data.data(), data.size()));
    if (!engine) { std::cerr << "engine load failed\n"; return 1; }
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
    const size_t inBytes  = size_t(3) * inH * inW * sizeof(float);
    const size_t outBytes = size_t(rows) * cols * sizeof(float);
    void* dIn = nullptr;
    void* dOut = nullptr;
    cudaMalloc(&dIn, inBytes);
    cudaMalloc(&dOut, outBytes);
    context->setTensorAddress(inName, dIn);     // "input tensor lives here"
    context->setTensorAddress(outName, dOut);   // "write output here"
    cudaStream_t stream;
    cudaStreamCreate(&stream);
    std::vector<float> out(size_t(rows) * cols);   // CPU copy of the output

    // ---------------------------------------------------------------- 4. video in/out
    cv::VideoCapture cap(argv[2]);
    if (!cap.isOpened()) { std::cerr << "cannot open " << argv[2] << "\n"; return 1; }
    const int W = int(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int H = int(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    double fps = cap.get(cv::CAP_PROP_FPS);
    if (fps <= 0) fps = 30;
    cv::VideoWriter writer(argv[3], cv::VideoWriter::fourcc('m', 'p', '4', 'v'), fps, cv::Size(W, H));
    if (!writer.isOpened()) { std::cerr << "cannot open writer " << argv[3] << "\n"; return 1; }

    // ---------------------------------------------------------------- 5. frame loop
    cv::Mat frame;
    int n = 0;
    auto start = std::chrono::steady_clock::now();
    while (cap.read(frame)) {
        auto t0 = std::chrono::steady_clock::now();

        // --- preprocess: letterbox = resize keeping aspect ratio, pad with gray 114
        float scale = std::min(inW / float(W), inH / float(H));
        int newW = int(W * scale), newH = int(H * scale);
        int padX = (inW - newW) / 2, padY = (inH - newH) / 2;
        cv::Mat resized, boxed;
        cv::resize(frame, resized, cv::Size(newW, newH));
        cv::copyMakeBorder(resized, boxed, padY, inH - newH - padY, padX, inW - newW - padX,
                           cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));
        // blobFromImage: pixels/255, BGR->RGB, HWC->CHW. Result is 1x3x640x640 float.
        cv::Mat blob = cv::dnn::blobFromImage(boxed, 1.0 / 255.0, cv::Size(), cv::Scalar(), true, false);

        // --- inference: copy in, run, copy out (all queued on one stream, in order)
        cudaMemcpyAsync(dIn, blob.ptr<float>(), inBytes, cudaMemcpyHostToDevice, stream);
        context->enqueueV3(stream);
        cudaMemcpyAsync(out.data(), dOut, outBytes, cudaMemcpyDeviceToHost, stream);
        cudaStreamSynchronize(stream);   // wait until the output is actually here

        // --- postprocess: each row = cx,cy,w,h,obj,cls0..cls79 (in 640x640 pixels)
        std::vector<cv::Rect> boxes;
        std::vector<float> scores;
        std::vector<int> classIds;
        for (int i = 0; i < rows; ++i) {
            const float* r = &out[size_t(i) * cols];
            if (r[4] < CONF) continue;                          // objectness too low
            cv::Mat clsScores(1, cols - 5, CV_32F, (void*)(r + 5));
            cv::Point best;
            double bestScore;
            cv::minMaxLoc(clsScores, nullptr, &bestScore, nullptr, &best);
            float conf = r[4] * float(bestScore);               // obj * class prob
            if (conf < CONF) continue;
            // undo the letterbox to get original-frame pixels
            float x = (r[0] - r[2] / 2 - padX) / scale;
            float y = (r[1] - r[3] / 2 - padY) / scale;
            boxes.emplace_back(int(x), int(y), int(r[2] / scale), int(r[3] / scale));
            scores.push_back(conf);
            classIds.push_back(best.x);
        }
        // NMS: keep the best box among heavily overlapping ones.
        // (Across all classes at once, which is fine for most videos.)
        std::vector<int> keep;
        cv::dnn::NMSBoxes(boxes, scores, CONF, IOU, keep);

        // --- draw
        for (int k : keep) {
            cv::rectangle(frame, boxes[k], cv::Scalar(0, 255, 0), 2);
            std::string label = std::string(kNames[classIds[k] % 80]) + " " +
                                cv::format("%.2f", scores[k]);
            cv::putText(frame, label, boxes[k].tl() + cv::Point(0, -5),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
        }
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        cv::putText(frame, cv::format("%.1f ms  %.0f FPS", ms, 1000.0 / ms), {10, 25},
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);

        writer.write(frame);
        if (++n % 100 == 0) std::cout << "frame " << n << "  " << ms << " ms\n";
    }

    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::cout << n << " frames, " << n / secs << " FPS overall -> " << argv[3] << "\n";

    cudaFree(dIn);
    cudaFree(dOut);
    cudaStreamDestroy(stream);
    return 0;
}