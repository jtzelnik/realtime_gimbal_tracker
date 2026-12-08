#pragma once

#include "frame_buffer.hpp"

#include <NvInfer.h>            // TensorRT
#include <opencv2/opencv.hpp>   // OpenCV 
#include <cuda_runtime_api.h>    // cudaMalloc / cudaMemcpy  

#include <memory>  // std::unique_ptr
#include <vector>  // std::vector


namespace perception {
    struct CudaHostDeleter {
        void operator()(float* ptr) const noexcept;
    };

    struct CudaDeleter {
        void operator()(void* ptr) const noexcept;
    };

    class Logger : public nvinfer1::ILogger {
        public:
        void log(Severity s, const char* msg) noexcept override;
    };

    class Inference{
        public:
            explicit Inference(const char*, perception::FrameBuffer(&)[2]);
            void infer(const perception::FrameBuffer&);
            void destroy();
            const cudaStream_t& getStream() const {return stream_;}
            const int& getInBatch() const {return netInBatch_;}
            const int& getInChannels_() const {return netInChannels_;}
            const int& getInH() const {return netInH_;}
            const int& getInW() const {return netInW_;}
            const int& getOutRows() const {return netOutCandidates_;}
            const int& getOutCols() const {return netOutPredictions_;}
            const std::unique_ptr<float[], CudaHostDeleter>& getHostOutput() const {return hostOutputPtr_;}

        private:
        void loadEngine(const char*);
        void allocateMemory(perception::FrameBuffer(&)[2]);
        void createGraph();

        Logger logger_{};
        std::unique_ptr<nvinfer1::IRuntime> runtime_{};
        std::unique_ptr<nvinfer1::ICudaEngine> engine_{};
        std::unique_ptr<nvinfer1::IExecutionContext> context_{};
        std::unique_ptr<void, CudaDeleter> deviceInputPtr_{};
        std::unique_ptr<void, CudaDeleter> deviceOutputPtr_{};
        std::unique_ptr<float[], CudaHostDeleter> hostOutputPtr_{};
        std::unique_ptr<float[], CudaHostDeleter> hostInputPtr_[2]{};
        cudaGraphExec_t graphExec_{};
        cudaStream_t stream_{};
        size_t inBytes_{};
        size_t outBytes_{};
        int netInBatch_, netInChannels_, netInH_, netInW_, netOutCandidates_, netOutPredictions_;
    };
}

