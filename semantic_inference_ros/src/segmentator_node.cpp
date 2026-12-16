/*
 Author 2025 Oriol Martínez @fetty31

 */

#include "semantic_inference_ros/segmentator_node.hpp"

namespace semantic_inference_ros {

void declare_config(SegmentatorNode::Config& config) {
  using namespace config;
  name("SegmentatorNode::Config");
  field(config.segmenter, "segmenter");
  field(config.image_rotator, "image_rotator");
  field(config.recolor, "recolor");
  field(config.show_config, "show_config");
  field(config.publish_color, "publish_color");
  field(config.publish_overlay, "publish_overlay");
  field(config.publish_labels, "publish_labels");
  field(config.overlay_alpha, "overlay_alpha");
  field(config.output_size, "output_size");
  field(config.fast_debayer, "fast_debayer");
  field(config.png_compression, "png_compression");
  checkCondition(config.output_size == "model" || config.output_size == "input",
                 "output_size must be 'model' or 'input'");
}

namespace {

// Half-resolution demosaic: every 2x2 Bayer cell becomes one RGB pixel
// (R, mean of both G, B). Output channel order is R,G,B like cv_bridge "rgb8".
// Returns an empty Mat for encodings it does not handle.
cv::Mat binDebayer(const sensor_msgs::msg::Image& msg) {
  int r_row, r_col;  // position of R in the 2x2 cell; B is the opposite corner
  if (msg.encoding == "bayer_rggb8") { r_row = 0; r_col = 0; }
  else if (msg.encoding == "bayer_bggr8") { r_row = 1; r_col = 1; }
  else if (msg.encoding == "bayer_grbg8") { r_row = 0; r_col = 1; }
  else if (msg.encoding == "bayer_gbrg8") { r_row = 1; r_col = 0; }
  else { return {}; }

  const int out_rows = static_cast<int>(msg.height) / 2;
  const int out_cols = static_cast<int>(msg.width) / 2;
  cv::Mat rgb(out_rows, out_cols, CV_8UC3);
  const int b_row = 1 - r_row, b_col = 1 - r_col;
  const uint8_t* data = msg.data.data();
  cv::parallel_for_(cv::Range(0, out_rows), [&](const cv::Range& range) {
    for (int y = range.start; y < range.end; ++y) {
      const uint8_t* rows[2] = {data + (2 * y) * msg.step, data + (2 * y + 1) * msg.step};
      uint8_t* out = rgb.ptr<uint8_t>(y);
      for (int x = 0; x < out_cols; ++x) {
        const int c = 2 * x;
        out[3 * x + 0] = rows[r_row][c + r_col];
        out[3 * x + 1] = static_cast<uint8_t>(
            (rows[r_row][c + 1 - r_col] + rows[b_row][c + 1 - b_col] + 1) >> 1);
        out[3 * x + 2] = rows[b_row][c + b_col];
      }
    }
  });
  return rgb;
}

double msSince(const builtin_interfaces::msg::Time& stamp, const rclcpp::Time& now) {
  return (now - rclcpp::Time(stamp, now.get_clock_type())).seconds() * 1000.0;
}

}  // namespace

SegmentatorNode::Config SegmentatorNode::loadConfig(const rclcpp::NodeOptions& options)
{
    // Standalone executable: config_utilities arguments on the command line.
    // Component (ComposableNode): no free-form arguments, so the same inputs
    // come as parameters: config_files (list, "path" or "path@namespace") and
    // config_yaml (inline YAML).
    auto args = options.arguments();
    const auto files = this->declare_parameter<std::vector<std::string>>(
        "config_files", std::vector<std::string>{});
    const auto yaml = this->declare_parameter<std::string>("config_yaml", "");
    for (const auto& f : files) {
        args.push_back("--config-utilities-file");
        args.push_back(f);
    }
    if (!yaml.empty()) {
        args.push_back("--config-utilities-yaml");
        args.push_back(yaml);
    }
    return config::fromCLI<Config>(args);
}

SegmentatorNode::SegmentatorNode(const rclcpp::NodeOptions& options)
            : Node("segmentator_node", options),
                config(loadConfig(options)),
                image_rotator_(config.image_rotator),
                image_recolor_(config.recolor)
{
    config::checkValid(config);

    if (config.show_config)
        std::cout << config::toString(config) << std::endl;

    std::cout << "SegmentatorNode::SegmentatorNode() config checked\n";
    init();
}

SegmentatorNode::~SegmentatorNode() = default;

void SegmentatorNode::init()
{
    try {
        segmenter_ = std::make_unique<semantic_inference::Segmenter>(config.segmenter);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "SEGMENTATOR_NODE:: Segmenter constructor exception: %s", e.what());
        throw e;
    }

    if (config.publish_labels) {
        labels_pub_ = this->create_publisher<semantic_inference_msgs::msg::Labels>("~/semantic/labels", 1);
    }

    if (config.publish_color) {
        color_pub_ = image_transport::create_publisher(this, "~/semantic_color/image_raw");
        
    }

    if (config.publish_overlay) {
        overlay_pub_ = image_transport::create_publisher(this, "~/semantic_overlay/image_raw");
    }

    segmented_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "~/semantic/image_raw",
        rclcpp::SensorDataQoS().keep_last(1).best_effort());

    segmented_compressed_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "~/semantic/image_raw/compressed",
        rclcpp::SensorDataQoS().keep_last(1).best_effort());

    sub_ = image_transport::create_subscription(this,
                                                "color/image_raw",
                                                std::bind(&SegmentatorNode::imageCallback, this, std::placeholders::_1),
                                                "raw",  // transport hint
                                                // Newest frame only: with the default (reliable, depth 10)
                                                // frames queue up when inference is close to the camera
                                                // period, and labels come out 200-300 ms old.
                                                rclcpp::SensorDataQoS().keep_last(1).get_rmw_qos_profile()
                                                );
}

void SegmentatorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg)
{
    runSegmentation(msg);
}

void SegmentatorNode::runSegmentation(const sensor_msgs::msg::Image::ConstSharedPtr& msg)
{

    auto start_time = std::chrono::system_clock::now();
    const double age_in = msSince(msg->header.stamp, this->now());

    cv::Mat image;
    if (config.fast_debayer) {
        image = binDebayer(*msg);
    }
    cv_bridge::CvImageConstPtr img_ptr;
    if (image.empty()) {
        try {
            img_ptr = cv_bridge::toCvShare(msg, "rgb8");
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "SEGMENTATOR_NODE:: cv_bridge exception: %s", e.what());
            return;
        }
        image = img_ptr->image;
    }

    RCLCPP_INFO_STREAM_ONCE(this->get_logger(),
            "Input encoding: " << msg->encoding << " " << msg->width << " x " << msg->height
                << " -> network input from " << image.cols << " x " << image.rows
                << (img_ptr ? " (cv_bridge)" : " (2x2 bin debayer)"));

    auto r_start = std::chrono::system_clock::now();
    const auto rotated = image_rotator_.rotate(image);
    auto r_end = std::chrono::system_clock::now();

    auto m_start = std::chrono::system_clock::now();
    const auto result = segmenter_->infer(rotated);
    auto m_end = std::chrono::system_clock::now();

    if (!result) {
        RCLCPP_ERROR(this->get_logger(), "SEGMENTATOR_NODE:: failed to run inference!");
        return;
    }

    auto r2_start = std::chrono::system_clock::now();
    const auto derotated = image_rotator_.derotate(result.labels);
    auto r2_end = std::chrono::system_clock::now();

    auto p_start = std::chrono::system_clock::now();
    const cv::Size out_size = config.output_size == "input"
        ? cv::Size(static_cast<int>(msg->width), static_cast<int>(msg->height))
        : derotated.size();
    publish(msg->header, derotated, image, out_size);
    auto p_end = std::chrono::system_clock::now();

    static std::chrono::duration<double> elapsed_time, m_elapsed_time, r_elapsed_time, r2_elapsed_time, p_elapsed_time;
    elapsed_time = p_end - start_time;
    m_elapsed_time = m_end - m_start;
    r_elapsed_time = r_end - r_start;
    r2_elapsed_time = r2_end - r2_start;
    p_elapsed_time = p_end - p_start;

    const std::chrono::duration<double> pre_elapsed = r_start - start_time;
    RCLCPP_INFO_STREAM(this->get_logger(), "Segmentation total time: " << elapsed_time.count()*1000.0 << " ms");
    RCLCPP_INFO_STREAM(this->get_logger(), "   input age at callback: " << age_in << " ms");
    RCLCPP_INFO_STREAM(this->get_logger(), "   only debayer: " << pre_elapsed.count()*1000.0 << " ms");
    RCLCPP_INFO_STREAM(this->get_logger(), "   only inference: " << m_elapsed_time.count()*1000.0 << " ms");
    RCLCPP_DEBUG_STREAM(this->get_logger(), "   only rotate: " << r_elapsed_time.count()*1000.0 << " ms");
    RCLCPP_DEBUG_STREAM(this->get_logger(), "   only derotate: " << r2_elapsed_time.count()*1000.0 << " ms");
    RCLCPP_INFO_STREAM(this->get_logger(), "   only output publish: " << p_elapsed_time.count()*1000.0 << " ms");
}

void SegmentatorNode::publish(const std_msgs::msg::Header& header,
                                const cv::Mat& labels,
                                const cv::Mat& color_in,
                                const cv::Size& output_size)
{
    // color/overlay are drawn at the size of the published labels
    cv::Mat color = color_in;
    if ((config.publish_color || config.publish_overlay) && color.size() != output_size) {
        cv::resize(color_in, color, output_size, 0, 0, cv::INTER_AREA);
    }


    if (labels.empty() || color.empty()) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "SEGMENTATOR_NODE:: invalid inputs: color=" 
                            << std::boolalpha << !color.empty()
                            << ", labels=" << !labels.empty()
                            );
        return;
    }

    // Publish segmented image
    if (label_image_.image.size() != output_size) {
        // we can't support 32SC1, so we do 16SC1 signed to distinguish from depth
        label_image_.encoding = "16SC1";
        label_image_.image = cv::Mat(output_size, CV_16SC1);
    }

    label_image_.header = header;
    image_recolor_.relabelImage(labels, label_image_.image);
    label_image_u8_.header = header;
    label_image_u8_.encoding = "mono8";
    label_image_.image.convertTo(label_image_u8_.image, CV_8UC1);
    label_image_u8_.image.setTo(255, label_image_.image == -1);
    segmented_pub_->publish(*label_image_u8_.toImageMsg());

    sensor_msgs::msg::CompressedImage compressed_msg;
    compressed_msg.header = header;
    compressed_msg.format = "mono8; png compressed";
    static const std::vector<int> png_params = {
        cv::IMWRITE_PNG_COMPRESSION, config.png_compression,
        cv::IMWRITE_PNG_STRATEGY, cv::IMWRITE_PNG_STRATEGY_RLE};  // label images: long runs
    if (cv::imencode(".png", label_image_u8_.image, compressed_msg.data, png_params)) {
        segmented_compressed_pub_->publish(compressed_msg);
    } else {
        RCLCPP_WARN(this->get_logger(), "SEGMENTATOR_NODE:: failed to encode semantic image as PNG");
    }

    if (!config.publish_color && !config.publish_overlay) {
        return;
    }

    // Publish colored image
    if (color_image_.image.size() != output_size) {
        color_image_.encoding = "rgb8";
        color_image_.image = cv::Mat(color.rows, color.cols, CV_8UC3);
    }

    color_image_.header = header;
    image_recolor_.recolorImage(label_image_.image, color_image_.image);
    if (config.publish_color) {
        color_pub_.publish(color_image_.toImageMsg());
    }

    if (!config.publish_overlay) {
        return;
    }

    // Publish overlay image
    if (overlay_image_.image.size() != output_size) {
        overlay_image_.encoding = "rgb8";
        overlay_image_.image = cv::Mat(color.rows, color.cols, CV_8UC3);
    }

    overlay_image_.header = header;
    cv::addWeighted(color_image_.image,
                    config.overlay_alpha,
                    color,
                    (1.0 - config.overlay_alpha),
                    0.0,
                    overlay_image_.image);
    overlay_pub_.publish(overlay_image_.toImageMsg());

    // Publish detected labels
    if(config.publish_labels)
        labels_pub_->publish(extractLabels());
}

semantic_inference_msgs::msg::Labels SegmentatorNode::extractLabels()
{
    semantic_inference_msgs::msg::Labels msg;

    using semantic_inference::Label; // int16_t
    static auto name_map = image_recolor_.getNameRemap(); // std::map<Label, std::string>
    std::unordered_set<std::string> name_set;

    for (int r = 0; r < label_image_.image.rows; ++r) {
        for (int c = 0; c < label_image_.image.cols; ++c) {
            const auto class_id = label_image_.image.at<Label>(r, c);

            const auto iter = name_map.find(class_id);
            if (iter != name_map.end()) {
                name_set.insert(iter->second.data());
            }else{
                name_set.insert("unknown");
            }
        }
    }

    for(std::string key : name_set){
        msg.labels.push_back(key);
    }

    return msg;
}

} // semantic_inference_ros

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(semantic_inference_ros::SegmentatorNode)
