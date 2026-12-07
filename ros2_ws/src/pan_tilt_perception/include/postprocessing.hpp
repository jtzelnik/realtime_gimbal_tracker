#include "inference.hpp"
#include "preprocessing.hpp"

namespace perception{
    class Postprocessing{
        public:
        explicit Postprocessing(const float&, const float&);
        void unpackBoxes(const perception::Inference&, const perception::Preprocessing&);
        void NMS(int&, const FrameBuffer&);
        void drawAnnotations(const FrameBuffer&);
        const std::vector<cv::Rect>& getBoxes() const {return boxes_;}
        const std::vector<float>& getScores() const {return scores_;}
        const std::vector<int>& getClassIds() const {return classIds_;}
        const std::vector<int>& getKeep() const {return keep_;}

        private:
        //  bounding box coordinates and dimensions
        std::vector<cv::Rect> boxes_{};
        //  detection confidence scores
        std::vector<float> scores_;
        //  integer identifiers of predicted classes
        std::vector<int> classIds_;
        // NMS: keep the best box among heavily overlapping ones.
        // (Across all classes at once, which is fine for most videos.)
        //  create a vector for indices of surviving bounding boxes
        std::vector<int> keep_;
        float CONF_{}, IOU_{};
        static constexpr const char* kNames_[] = {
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
    };
}