#include "postprocessing.hpp"

#include <iostream>    // std::cout
#include <stdexcept>   // std::runtime_error
#include <vector>      // std::vector
#include <string>      // std::string

// How many classes the loaded engine outputs. unpackBoxes() sets it from the
// engine's output shape on every frame; 80 = a stock COCO model.
static int gNumClasses = 80;

// Text shown for a detection. A 1-class engine is our fine-tuned remote model,
// whose class 0 is "remote"; the COCO table's entry 0 would wrongly say "person".
static std::string className(const char* cocoName){
    if (gNumClasses == 1) return "remote";
    return cocoName;
}

// Which detector's output to decode is chosen at COMPILE time:
//   YOLO26 defined     -> YOLO26 (also YOLOv8/YOLO11) output [1, 84, 8400]
//   YOLO26 not defined -> YOLOv5 output [1, 25200, 85]
// CMakeLists.txt defines YOLO26 when the option USE_YOLO26 is ON (the default).
// Build for YOLOv5 with:  colcon build ... --cmake-args -DUSE_YOLO26=OFF
// The engine_path in all.launch.py must point at an engine of the same model.

perception::Postprocessing::Postprocessing(const float& CONF, const float& IOU){
    CONF_ = CONF;
    IOU_ = IOU;
#if defined(PERCEPTION_YOLO26)
    std::cout << "Postprocessing: YOLO26 decoder (expects output 84 x 8400)\n";
#else
    std::cout << "Postprocessing: YOLOv5 decoder (expects output 25200 x 85)\n";
#endif
}

#if defined(PERCEPTION_YOLO26)

// YOLO26 output (default one-to-many head), shape [1, 84, 8400], stored row after row:
//   rows 0..3  : cx, cy, w, h of every candidate box, in 640x640 letterbox pixels
//   rows 4..83 : the 80 COCO class scores, already 0..1 (no separate objectness)
//   column i   : candidate i (8400 of them)
// So the value "attribute a of candidate i" sits at out[a * 8400 + i].
void perception::Postprocessing::unpackBoxes(const perception::Inference& inference, const perception::Preprocessing& preprocessing){
        boxes_.clear();
        scores_.clear();
        classIds_.clear();
        keep_.clear();

        const int attrs = inference.getOutRows();         // 84 = 4 box values + 80 classes
        const int cands = inference.getOutCols();         // 8400 candidate boxes
        if (attrs > cands || attrs < 5)                   // e.g. a YOLOv5 engine is 25200 x 85
            throw std::runtime_error("unexpected output shape: expected [1, 4+classes, candidates] (YOLO26/v8 layout)");
        const int numClasses = attrs - 4;                 // 80 (COCO) or 1 (remote model)
        gNumClasses = numClasses;                         // remembered for the label text
        const float* out = inference.getHostOutput().get();   // start of the CPU copy of the output

        // Best class per candidate. Walk the score rows one at a time: each row is 8400
        // floats in a row in memory, which is much faster than jumping 8400 floats per read.
        std::vector<float> bestScore(cands, CONF_);       // a class must beat the threshold
        std::vector<int> bestClass(cands, -1);            // -1 = nothing beat it
        for (int c = 0; c < numClasses; ++c) {
            const float* row = out + size_t(4 + c) * cands;   // scores of class c for all candidates
            for (int i = 0; i < cands; ++i) {
                if (row[i] > bestScore[i]) {
                    bestScore[i] = row[i];
                    bestClass[i] = c;
                }
            }
        }

        const float* cxRow = out;                         // row 0
        const float* cyRow = out + size_t(1) * cands;     // row 1
        const float* wRow  = out + size_t(2) * cands;     // row 2
        const float* hRow  = out + size_t(3) * cands;     // row 3
        const float scale = preprocessing.getScale();
        const float padX  = float(preprocessing.getPadX());
        const float padY  = float(preprocessing.getPadY());

        for (int i = 0; i < cands; ++i) {
            if (bestClass[i] < 0) continue;              // no class above the threshold
            // undo the letterbox to get original-frame pixels (top-left corner, width, height)
            const float x = (cxRow[i] - wRow[i] / 2 - padX) / scale;
            const float y = (cyRow[i] - hRow[i] / 2 - padY) / scale;
            boxes_.emplace_back(int(x), int(y), int(wRow[i] / scale), int(hRow[i] / scale));
            scores_.push_back(bestScore[i]);
            classIds_.push_back(bestClass[i]);
        }
}


#else   // YOLOv5

// YOLOv5 output, shape [1, 25200, 85]: one row per candidate box,
//   columns 0..3 = cx, cy, w, h (640x640 letterbox pixels), 4 = objectness, 5..84 = class scores.
void perception::Postprocessing::unpackBoxes(const perception::Inference& inference, const perception::Preprocessing& preprocessing){
        boxes_.clear();
        scores_.clear();
        classIds_.clear();
        keep_.clear();

        if (inference.getOutCols() > inference.getOutRows())  // e.g. a YOLO26 engine is 84 x 8400
            throw std::runtime_error("unexpected output shape: expected [1, candidates, 5+classes] (YOLOv5 layout)");
        gNumClasses = inference.getOutCols() - 5;            // 85 - 5 = 80 classes

        for (int i = 0; i < inference.getOutRows(); ++i) {
        //  pointer to beginning of current candidate bounding box's 85 attributes
        const float* r = &(inference.getHostOutput())[size_t(i) * inference.getOutCols()];
        //  reject candidate if objectness score is below confidence threshold
        if (r[4] < CONF_) continue;                          // objectness too low
        // --- Find the highest-scoring class
            //  (rows, cols(classes), 32-bit float, address of first class score)
        cv::Mat clsScores(1, inference.getOutCols() - 5, CV_32F, (void*)(r + 5));
        //  variables for location and value of largest class score
        cv::Point best; // x and y coords
        double bestScore;
        //  (search matrix, dont return min, return max, dont return min coords, return max coords)
        cv::minMaxLoc(clsScores, nullptr, &bestScore, nullptr, &best);
        //  Calculate detection confidence
        float conf = r[4] * float(bestScore);               // obj * class prob
        //  reject candidates with combined confidence below threshold
        if (conf < CONF_) continue;
        // undo the letterbox to get original-frame pixels
        float x = (r[0] - r[2] / 2 - preprocessing.getPadX()) / preprocessing.getScale();
        float y = (r[1] - r[3] / 2 - preprocessing.getPadY()) / preprocessing.getScale();
        //  construct cv::Rect in boxes vector
        boxes_.emplace_back(int(x), int(y), int(r[2] / preprocessing.getScale()), int(r[3] / preprocessing.getScale()));
        //  append confidence score and predicted class ID's
        scores_.push_back(conf);
        classIds_.push_back(best.x);
    }
}

#endif  // YOLO26

void perception::Postprocessing::NMS(int& n, const FrameBuffer& buffer){

    cv::dnn::NMSBoxes(boxes_, scores_, CONF_, IOU_, keep_);

    if (++n % 60 == 0) {

        double ageMs =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - buffer.timestamp
            ).count();

        std::cout << "Frame: " << buffer.sequenceNumber
                << " | Objects: " << keep_.size()
                << " | Age: " << ageMs << " ms\n";

        for (int k : keep_) {
            std::cout << className(kNames_[classIds_[k] % 80])
                    << " | Confidence: " << scores_[k]
                    << " | Box: " << boxes_[k]
                    << '\n';
        }
    }
}

void perception::Postprocessing::drawAnnotations(const FrameBuffer& buffer){
    for (int k : keep_) {
        cv::rectangle(buffer.frame, boxes_[k], cv::Scalar(0, 255, 0), 2);
        std::string label = className(kNames_[classIds_[k] % 80]) + " " + cv::format("%.2f", scores_[k]);
        cv::putText(buffer.frame, label, boxes_[k].tl() + cv::Point(0, -5), cv::FONT_HERSHEY_SIMPLEX, 2, cv::Scalar(0, 255, 0), 2);
    }
}
