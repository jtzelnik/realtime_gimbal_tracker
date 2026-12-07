#include "inference.hpp"
#include "camera.hpp"
#include "preprocessing.hpp"
#include "postprocessing.hpp"
#include "frame_buffer.hpp"

#include <opencv2/core.hpp>   // OpenCV 
#include <nvtx3/nvToolsExt.h>

#include <iostream> //std::cerr
#include <chrono>

int main(int argc, char** argv) {
    if (argc < 2){
        std::cerr << "Usage: " << argv[0] << " model.engine\n";
        return 1;
    }

    const float CONF = 0.25f;
    const float IOU = 0.45f;

    perception::FrameBuffer buffers[2];

    perception::Inference inference{argv[1], buffers};
    
    perception::OAK_D oak_d;

    perception::Preprocessing preprocessing(
        oak_d.getW(),
        oak_d.getH(),
        inference.getInW(),
        inference.getInH()
    );

    perception::Postprocessing postprocessing(CONF, IOU);
    
        //counter for processed frames
    int n {}, current{};
    //  store the starting time of the entire processing loop
    auto start = std::chrono::steady_clock::now();
    bool ready = preprocessing.prepareFrame(buffers[current], oak_d.getQueue(), true);

    while (ready && oak_d.getPipeline().isRunning()) {

        //  record start time of processing current frame
        auto t0 = std::chrono::steady_clock::now();
        int next = 1 - current;

        /************************************************************************************/
        nvtxRangePushA("INFERENCE");

        inference.infer(buffers[next]);
     
        /******************************************/
        nvtxRangePushA("PREPARE NEXT FRAME");

        //  Prepare next frame while GPU is working
        bool nextReady = preprocessing.prepareFrame(buffers[next], oak_d.getQueue(), false);

        nvtxRangePop(); // pop prepare next frame
        /******************************************/
        nvtxRangePushA("Synchronization");
        

        cudaStreamSynchronize(inference.getStream());   // wait until the output is actually here

        nvtxRangePop(); // pop synchronization
        /******************************************/

        nvtxRangePop(); // pop inference
        /************************************************************************************/
        nvtxRangePushA("POSTPROCESSING");
         /******************************************/
        nvtxRangePushA("Box Extraction");

        // Reference the original CURRENT image
        //cv::Mat& frame = buffers[current].frame;

        // --- postprocess: each row = cx,cy,w,h,obj,cls0..cls79 (in 640x640 pixels)
        postprocessing.unpackBoxes(inference, preprocessing);
        
        nvtxRangePop(); // pop box extraction
        /******************************************/
        nvtxRangePushA("NMS");

        postprocessing.NMS(n, buffers[current]);
        
        nvtxRangePop(); // pop NMS
        /******************************************/
        nvtxRangePushA("Draw Annotations");

        postprocessing.drawAnnotations(buffers[current]);

        
        nvtxRangePop(); // pop draw annotations
        /******************************************/
        nvtxRangePop(); // pop postprocessing
        /************************************************************************************/

        // Calculate per=frame processing time
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        cv::putText(buffers[current].frame, cv::format("%.1f ms  %.0f FPS", ms, 1000.0 / ms), {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);

        /******************************************
        nvtxRangePushA("Video Write");
        /******************************************/

        // Write the frame
            //  passes the frame to the video encoder, which encodes and writes it to the output video
        //writer.write(frame);

        /******************************************
        nvtxRangePop(); // pop video write
        /******************************************/

        // Advance to next frame
        if (!nextReady && oak_d.getPipeline().isRunning()) {
            nextReady = preprocessing.prepareFrame(buffers[next], oak_d.getQueue(), true);;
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

    cudaStreamSynchronize(inference.getStream());
    inference.destroy();
    return 0;
}
