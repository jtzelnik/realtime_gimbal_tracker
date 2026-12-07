#include "postprocessing.hpp"

perception::Postprocessing::Postprocessing(const float& CONF, const float& IOU){
    CONF_ = CONF;
    IOU_ = IOU;
}

void perception::Postprocessing::unpackBoxes(const perception::Inference& inference, const perception::Preprocessing& preprocessing){
        boxes_.clear();
        scores_.clear();
        classIds_.clear();
        keep_.clear();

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
            std::cout << kNames_[classIds_[k]]
                    << " | Confidence: " << scores_[k]
                    << " | Box: " << boxes_[k]
                    << '\n';
        }
    }
}

void perception::Postprocessing::drawAnnotations(const FrameBuffer& buffer){
    for (int k : keep_) {
        cv::rectangle(buffer.frame, boxes_[k], cv::Scalar(0, 255, 0), 2);
        std::string label = std::string(kNames_[classIds_[k] % 80]) + " " + cv::format("%.2f", scores_[k]);
        cv::putText(buffer.frame, label, boxes_[k].tl() + cv::Point(0, -5), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 255, 0), 1);
    }
}