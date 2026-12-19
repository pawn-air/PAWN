#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/empty.hpp"

#include <octomap/octomap.h>
#include <octomap/OcTree.h>
#include "octomap_msgs/msg/octomap.hpp"
#include "octomap_msgs/conversions.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace
{
struct VoxelIndex
{
    int x;
    int y;
    int z;

    bool operator==(const VoxelIndex &other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VoxelIndexHash
{
    std::size_t operator()(const VoxelIndex &k) const
    {
        std::size_t h1 = std::hash<int>{}(k.x);
        std::size_t h2 = std::hash<int>{}(k.y);
        std::size_t h3 = std::hash<int>{}(k.z);
        return h1 ^ (h2 * 0x9e3779b9 + (h1 << 6) + (h1 >> 2)) ^
               (h3 * 0x9e3779b9 + (h2 << 6) + (h2 >> 2));
    }
};

struct AngularBin
{
    int az;
    int el;

    bool operator==(const AngularBin &other) const
    {
        return az == other.az && el == other.el;
    }
};

struct AngularBinHash
{
    std::size_t operator()(const AngularBin &b) const
    {
        std::size_t h1 = std::hash<int>{}(b.az);
        std::size_t h2 = std::hash<int>{}(b.el);
        return h1 ^ (h2 * 0x9e3779b9 + (h1 << 6) + (h1 >> 2));
    }
};

constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
}  // namespace

/**
 * Kisi B - 3B Hacimsel Haritalama ve Engel Algilama Dugumu (OctomapMapperNode)
 *
 * Gercek DJI Tello ic mekan monokuler ORB-SLAM3 akisi icin stabilize edilmis surum:
 *  1. Olcek & Seyrek Bulut Stabilizasyonu:
 *     - /drone_<id>/slam/scale uzerinden gelen ust-akis (orb_slam_node) metrik olcegini takip eder
 *       ve yakin ic mekan duvarlarinda (0.5m - 6.0m) cift olceklemeyi engeller.
 *     - Olceksiz monokuler bulutlarda uc degerleri budanmis (trimmed) medyan derinlik ile
 *       target_median_depth (varsayilan 2.0m) olcegini kalibre eder.
 *     - Gercek Tello'nun baslangictaki seyrek nokta bulutlarinda (< sparse_cloud_threshold)
 *       adaptif komsuluk filtresi uygulayarak haritanin bos kalmasini onler.
 *  2. FOV & Okluzyon Korumali Raycasting:
 *     - orb_slam_node tum aktif harita noktalarini yayinladigi icin, yalnizca kameranin o anki
 *       gorus konisi (raycast_fov_deg) icindeki ve on plandaki engeller tarafindan perdelenmeyen
 *       noktalara isin izleme (raycasting) uygular; boylece duvar arkasi kazima onlenir.
 *  3. 3B Frontier Kumeleme & Guvenlik Filtresi:
 *     - Yalnizca yatay kesif sinirindaki (4-komsuluk) ve dolu duvarlardan guvenli mesafedeki
 *       serbest kupleri 26-baglantili 3B bilesenlere kumeler; tavan/zemin sacaklarini ve tekil
 *       isin deliklerini eleyerek kararli /autopilot/frontiers hedefleri uretir.
 *  4. Harita Sifirlama & Tracking Reset Toparlanmasi:
 *     - /drone_<id>/map/reset servisi, ic mekan uyumlu poz sicrama tespiti ve opsiyonel
 *       /drone_<id>/slam/tracking_state aboneligi ile Octree, olcek ve gorsel ciktilar temizlenir.
 */
class OctomapMapperNode : public rclcpp::Node
{
public:
    OctomapMapperNode()
    : Node("octomap_mapper_node"), has_pose_(false)
    {
        // --- Temel & Multi-Drone Parametreleri ---
        this->declare_parameter<int>("drone_id", 1);
        this->declare_parameter<std::string>("map_frame", "");
        this->declare_parameter<std::string>("pose_topic", "");
        this->declare_parameter<std::string>("cloud_topic", "");
        this->declare_parameter<bool>("convert_optical_to_flu", false);
        this->declare_parameter<double>("initial_scale", 1.0);

        // --- Monokuler Olcek (Metric Scale) Kalibrasyon Parametreleri ---
        this->declare_parameter<bool>("auto_scale", true);
        this->declare_parameter<double>("target_median_depth", 2.00); // Ic mekan Tello baslangic sahnesi (m)
        this->declare_parameter<double>("metric_depth_min", 0.50);    // Zaten metrik kabul edilen alt medyan derinlik (m)
        this->declare_parameter<double>("metric_depth_max", 6.00);    // Zaten metrik kabul edilen ust medyan derinlik (m)
        this->declare_parameter<bool>("publish_scaled_pose", true);
        this->declare_parameter<bool>("align_with_slam_pose", false);

        // --- Octree Parametreleri ---
        this->declare_parameter<double>("resolution", 0.08);
        this->declare_parameter<double>("prob_hit", 0.72);
        this->declare_parameter<double>("prob_miss", 0.42);
        this->declare_parameter<double>("clamping_min", 0.12);
        this->declare_parameter<double>("clamping_max", 0.97);

        // --- Faz 1: Gercek Tello Ic Mekan Filtreleme & Raycast Parametreleri ---
        this->declare_parameter<double>("min_range", 0.25);           // Kamera dibi parazit/oz-carpisma korumasi (m)
        this->declare_parameter<double>("max_range", 8.00);           // Ic mekan guvenilir monokuler menzil siniri (m)
        this->declare_parameter<double>("max_raycast_range", 4.50);   // Serbest uzay (free-space) isin kazima menzili (m)
        this->declare_parameter<bool>("relative_z_filter", true);
        this->declare_parameter<double>("min_z", -3.00);
        this->declare_parameter<double>("max_z", 3.00);
        this->declare_parameter<double>("outlier_radius", 0.45);      // Seyrek Tello bulutuna uyumlu komsuluk yaricapi (m)
        this->declare_parameter<int>("min_neighbors", 2);
        this->declare_parameter<int>("sparse_cloud_threshold", 80);   // <80 noktali baslangic bulutlarinda adaptif esik
        this->declare_parameter<bool>("use_fov_filter", true);        // Arkadaki eski harita noktalarina ters isin atma
        this->declare_parameter<double>("raycast_fov_deg", 110.0);    // Aktif raycast gorus konisi acisi (derece)
        this->declare_parameter<bool>("use_occlusion_filter", true);  // On duvar arkasindaki eski noktalara isin gecirme
        this->declare_parameter<double>("angular_bin_deg", 3.0);      // Okluzyon acisal kutu genisligi (derece)
        this->declare_parameter<double>("occlusion_margin", 0.35);    // En yakin yuzey arkasinda izin verilen kalinlik (m)

        // --- Faz 3: Kontrol & Kesif (Frontier) Parametreleri ---
        this->declare_parameter<double>("safety_check_radius", 1.50);
        this->declare_parameter<double>("drone_safety_radius", 0.30);
        this->declare_parameter<double>("frontier_min_z", -0.60);     // Tavan/zemin sacaklarini elemek icin ucus irtifa bandi
        this->declare_parameter<double>("frontier_max_z", 0.80);
        this->declare_parameter<double>("frontier_search_radius", 6.50);
        this->declare_parameter<double>("frontier_min_distance", 0.35);
        this->declare_parameter<double>("frontier_obstacle_clearance", 0.18);
        this->declare_parameter<int>("min_frontier_cluster_size", 4);
        this->declare_parameter<double>("max_frontier_cluster_span", 1.60);
        this->declare_parameter<int>("max_frontier_clusters", 32);

        // --- Faz 4: Tracking Reset Algilama Esikleri ---
        this->declare_parameter<double>("reset_min_prev_dist", 0.60);     // Ic mekanda kucuk hareket sonrasi reset yakalama (m)
        this->declare_parameter<double>("reset_origin_radius", 0.15);     // Yeni harita baslangic yaricapi (m)
        this->declare_parameter<double>("pose_jump_reset_threshold", 1.50);

        drone_id_ = this->get_parameter("drone_id").as_int();
        if (drone_id_ < 1) {
            throw std::runtime_error("drone_id must be >= 1");
        }

        const std::string prefix = "/drone_" + std::to_string(drone_id_);

        map_frame_ = this->get_parameter("map_frame").as_string();
        if (map_frame_.empty()) {
            map_frame_ = "drone_" + std::to_string(drone_id_) + "/slam_map";
        }

        std::string pose_topic = this->get_parameter("pose_topic").as_string();
        if (pose_topic.empty()) {
            pose_topic = prefix + "/slam/pose";
        }

        std::string cloud_topic = this->get_parameter("cloud_topic").as_string();
        if (cloud_topic.empty()) {
            cloud_topic = prefix + "/slam/map_points";
        }

        convert_optical_to_flu_ = this->get_parameter("convert_optical_to_flu").as_bool();
        initial_scale_ = static_cast<float>(this->get_parameter("initial_scale").as_double());
        if (!(initial_scale_ > 0.0f) || !std::isfinite(initial_scale_)) {
            initial_scale_ = 1.0f;
        }
        scale_ = initial_scale_;
        auto_scale_ = this->get_parameter("auto_scale").as_bool();
        target_median_depth_ = static_cast<float>(this->get_parameter("target_median_depth").as_double());
        metric_depth_min_ = static_cast<float>(this->get_parameter("metric_depth_min").as_double());
        metric_depth_max_ = static_cast<float>(this->get_parameter("metric_depth_max").as_double());
        publish_scaled_pose_ = this->get_parameter("publish_scaled_pose").as_bool();
        align_with_slam_pose_ = this->get_parameter("align_with_slam_pose").as_bool();

        scale_calibrated_ = !auto_scale_;

        resolution_ = this->get_parameter("resolution").as_double();
        if (resolution_ <= 0.0) {
            throw std::runtime_error("resolution must be > 0");
        }
        min_range_ = this->get_parameter("min_range").as_double();
        max_range_ = this->get_parameter("max_range").as_double();
        max_raycast_range_ = this->get_parameter("max_raycast_range").as_double();
        relative_z_filter_ = this->get_parameter("relative_z_filter").as_bool();
        min_z_ = this->get_parameter("min_z").as_double();
        max_z_ = this->get_parameter("max_z").as_double();
        outlier_radius_ = this->get_parameter("outlier_radius").as_double();
        min_neighbors_ = this->get_parameter("min_neighbors").as_int();
        sparse_cloud_threshold_ = this->get_parameter("sparse_cloud_threshold").as_int();
        use_fov_filter_ = this->get_parameter("use_fov_filter").as_bool();
        raycast_fov_deg_ = this->get_parameter("raycast_fov_deg").as_double();
        use_occlusion_filter_ = this->get_parameter("use_occlusion_filter").as_bool();
        angular_bin_deg_ = std::max(0.5, this->get_parameter("angular_bin_deg").as_double());
        occlusion_margin_ = std::max(0.05, this->get_parameter("occlusion_margin").as_double());

        safety_check_radius_ = this->get_parameter("safety_check_radius").as_double();
        drone_safety_radius_ = this->get_parameter("drone_safety_radius").as_double();
        frontier_min_z_ = this->get_parameter("frontier_min_z").as_double();
        frontier_max_z_ = this->get_parameter("frontier_max_z").as_double();
        frontier_search_radius_ = this->get_parameter("frontier_search_radius").as_double();
        frontier_min_distance_ = this->get_parameter("frontier_min_distance").as_double();
        frontier_obstacle_clearance_ = this->get_parameter("frontier_obstacle_clearance").as_double();
        min_frontier_cluster_size_ = std::max(1, static_cast<int>(this->get_parameter("min_frontier_cluster_size").as_int()));
        max_frontier_cluster_span_ = std::max(resolution_ * 2.0, this->get_parameter("max_frontier_cluster_span").as_double());
        max_frontier_clusters_ = std::max(1, static_cast<int>(this->get_parameter("max_frontier_clusters").as_int()));

        reset_min_prev_dist_ = static_cast<float>(this->get_parameter("reset_min_prev_dist").as_double());
        reset_origin_radius_ = static_cast<float>(this->get_parameter("reset_origin_radius").as_double());
        pose_jump_reset_threshold_ = static_cast<float>(this->get_parameter("pose_jump_reset_threshold").as_double());

        // --- Octree Baslatma ---
        octree_ = std::make_unique<octomap::OcTree>(resolution_);
        octree_->setProbHit(this->get_parameter("prob_hit").as_double());
        octree_->setProbMiss(this->get_parameter("prob_miss").as_double());
        octree_->setClampingThresMin(this->get_parameter("clamping_min").as_double());
        octree_->setClampingThresMax(this->get_parameter("clamping_max").as_double());

        // --- Yayincilar (Aboneliklerden once olusturulur ki callback'lerde guvenle kullanilsin) ---
        scaled_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            prefix + "/map/scaled_pose", 10);
        estimated_scale_pub_ = this->create_publisher<std_msgs::msg::Float32>(
            prefix + "/map/estimated_scale", 10);
        filtered_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            prefix + "/slam_points_filtered", 10);
        global_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/global_map/pointcloud", 10);
        octomap_pub_ = this->create_publisher<octomap_msgs::msg::Octomap>(
            prefix + "/octomap_binary", 10);
        occupied_markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            prefix + "/occupied_cells_vis_array", 10);
        closest_obstacle_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>(
            prefix + "/map/closest_obstacle", 10);
        collision_warn_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            prefix + "/map/collision_warning", 10);
        frontier_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            prefix + "/map/frontiers", 10);
        frontier_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
            prefix + "/map/frontier_markers", 10);
        autopilot_frontiers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/autopilot/frontiers", 10);

        // --- Abonelikler (Kisi A'dan Gelen Veriler) ---
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            pose_topic, 10,
            std::bind(&OctomapMapperNode::poseCallback, this, std::placeholders::_1));

        cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            cloud_topic, 10,
            std::bind(&OctomapMapperNode::cloudCallback, this, std::placeholders::_1));

        scale_sub_ = this->create_subscription<std_msgs::msg::Float32>(
            prefix + "/slam/scale", 10,
            [this](const std_msgs::msg::Float32::SharedPtr msg) {
                if (msg->data > 0.0f && std::isfinite(msg->data)) {
                    const bool scale_changed =
                        !upstream_scale_active_ || std::abs(msg->data - last_upstream_scale_) > 1e-3f;
                    upstream_scale_active_ = true;
                    last_upstream_scale_ = msg->data;
                    // orb_slam_node /slam/scale yayinladiginda pozu ve nokta bulutunu zaten bu
                    // olcekle carparak yayinliyor; cift olceklemeyi onlemek icin scale_ = 1.0 tutulur.
                    scale_ = 1.0f;
                    scale_calibrated_ = true;
                    if (has_pose_) {
                        current_pose_ = transformPoint(last_raw_pose_);
                    }
                    publishEstimatedScale(msg->data);

                    if (scale_changed && (octree_->getNumLeafNodes() > 0 || has_mapped_once_)) {
                        octree_->clear();
                        has_mapped_once_ = false;
                        clearPublishedVisuals(this->now());
                        RCLCPP_INFO(this->get_logger(),
                            "SLAM dugumunden yeni metrik olcek (%.4f) alindi -> Octree haritasi sifirlandi.",
                            msg->data);
                    } else {
                        RCLCPP_INFO(this->get_logger(),
                            "SLAM dugumunden metrik olcek (%.4f) senkronize edildi.", msg->data);
                    }
                }
            });

        // Opsiyonel: Is 1 (/drone_<id>/slam/tracking_state) mevcutsa kayip ve yeni harita gecislerini yakala
        tracking_state_sub_ = this->create_subscription<std_msgs::msg::String>(
            prefix + "/slam/tracking_state", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                const std::string &state = msg->data;
                if (state == last_tracking_state_) {
                    return;
                }
                if (state == "LOST") {
                    slam_tracking_lost_ = true;
                    RCLCPP_WARN(this->get_logger(),
                        "SLAM tracking LOST bildirildi -> yeni poz gelene kadar harita guncellemesi bekletiliyor.");
                } else if (state == "INITIALIZING") {
                    slam_tracking_lost_ = false;
                    if (has_mapped_once_ || octree_->getNumLeafNodes() > 0) {
                        resetMapState("SLAM tracking_state -> INITIALIZING", false);
                    }
                } else if (state == "TRACKING_OK") {
                    slam_tracking_lost_ = false;
                }
                last_tracking_state_ = state;
            });

        // --- Faz 4: Harita Sifirlama Servisi ---
        reset_srv_ = this->create_service<std_srvs::srv::Empty>(
            prefix + "/map/reset",
            [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
                   std::shared_ptr<std_srvs::srv::Empty::Response>) {
                resetMapState("Harita sifirlama servisi (/map/reset)", false);
            });

        RCLCPP_INFO(this->get_logger(),
            "OctomapMapperNode baslatildi! Drone: %d | Frame: %s | Cozunurluk: %.2f m | AutoScale: %s | FOV: %.0f deg",
            drone_id_, map_frame_.c_str(), resolution_, auto_scale_ ? "ON" : "OFF", raycast_fov_deg_);
    }

private:
    void publishEstimatedScale(float effective_scale)
    {
        std_msgs::msg::Float32 scale_msg;
        scale_msg.data = effective_scale;
        estimated_scale_pub_->publish(scale_msg);
    }

    void clearPublishedVisuals(const builtin_interfaces::msg::Time &stamp)
    {
        // Bos nokta bulutlari yayinla (GCS Map ve RViz eski noktalari tutmasin)
        const std::vector<Eigen::Vector3f> empty_pts;
        publishPointCloud(filtered_cloud_pub_, empty_pts, stamp);
        publishPointCloud(global_map_pub_, empty_pts, stamp);
        publishPointCloud(frontier_cloud_pub_, empty_pts, stamp);

        // RViz kuplerini temizle
        visualization_msgs::msg::Marker delete_cubes;
        delete_cubes.header.stamp = stamp;
        delete_cubes.header.frame_id = map_frame_;
        delete_cubes.action = visualization_msgs::msg::Marker::DELETEALL;
        visualization_msgs::msg::MarkerArray clear_occ_arr;
        clear_occ_arr.markers.push_back(delete_cubes);
        occupied_markers_pub_->publish(clear_occ_arr);

        // RViz frontier kurelerini temizle
        visualization_msgs::msg::Marker delete_frontiers;
        delete_frontiers.header.stamp = stamp;
        delete_frontiers.header.frame_id = map_frame_;
        delete_frontiers.action = visualization_msgs::msg::Marker::DELETEALL;
        frontier_marker_pub_->publish(delete_frontiers);

        // Autopilot icin bos MarkerArray gonder (markers=[] -> autopilot_node frontier listesini temizler)
        visualization_msgs::msg::MarkerArray empty_autopilot_frontiers;
        autopilot_frontiers_pub_->publish(empty_autopilot_frontiers);

        std_msgs::msg::Bool warn_msg;
        warn_msg.data = false;
        collision_warn_pub_->publish(warn_msg);
    }

    void resetMapState(const std::string &reason, bool clear_upstream_flag)
    {
        octree_->clear();
        has_mapped_once_ = false;
        if (clear_upstream_flag) {
            upstream_scale_active_ = false;
        }

        if (upstream_scale_active_) {
            // Ust akis (orb_slam_node) kendi metrik olcegini uyguladigi icin cift olcekleme yapma
            scale_ = 1.0f;
            scale_calibrated_ = true;
        } else {
            scale_ = initial_scale_;
            scale_calibrated_ = !auto_scale_;
        }

        if (has_pose_) {
            current_pose_ = transformPoint(last_raw_pose_);
        }
        clearPublishedVisuals(this->now());
        RCLCPP_INFO(this->get_logger(),
            "%s -> Octree haritasi temizlendi (scale=%.4f, calibrated=%s).",
            reason.c_str(), scale_, scale_calibrated_ ? "true" : "false");
    }

    // Koordinat donusumu yardimcisi (Optical [X-sag, Y-asagi, Z-ileri] -> FLU [X-ileri, Y-sol, Z-yukari])
    Eigen::Vector3f transformPoint(const Eigen::Vector3f &pt_in) const
    {
        const float s = align_with_slam_pose_ ? 1.0f : scale_;
        Eigen::Vector3f scaled = pt_in * s;
        if (!convert_optical_to_flu_) {
            return scaled;
        }
        return Eigen::Vector3f(scaled.z(), -scaled.x(), -scaled.y());
    }

    Eigen::Matrix3f computeFluRotation(const Eigen::Quaternionf &q_raw) const
    {
        if (!convert_optical_to_flu_) {
            return q_raw.toRotationMatrix();
        }
        Eigen::Matrix3f R_flu_opt;
        R_flu_opt <<  0.0f,  0.0f, 1.0f,
                     -1.0f,  0.0f, 0.0f,
                      0.0f, -1.0f, 0.0f;
        return R_flu_opt * q_raw.toRotationMatrix() * R_flu_opt.transpose();
    }

    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        Eigen::Vector3f raw_pos(
            static_cast<float>(msg->pose.position.x),
            static_cast<float>(msg->pose.position.y),
            static_cast<float>(msg->pose.position.z));
        if (!raw_pos.allFinite()) {
            return;
        }

        Eigen::Quaternionf q(
            static_cast<float>(msg->pose.orientation.w),
            static_cast<float>(msg->pose.orientation.x),
            static_cast<float>(msg->pose.orientation.y),
            static_cast<float>(msg->pose.orientation.z));
        if (!q.coeffs().allFinite() || q.norm() < 1e-6f) {
            q = Eigen::Quaternionf::Identity();
        } else {
            q.normalize();
        }

        // Yeni poz geldigine gore SLAM su an aktif takip yapiyor
        slam_tracking_lost_ = false;

        // Ic mekan uyumlu SLAM reset (yeni harita) tespiti:
        // 1) Drone en az reset_min_prev_dist_ (orn. 0.60m) acilmisken aniden orijine (<0.15m) donduyse, VEYA
        // 2) Tek adımda buyuk bir sicrama (>1.5m) ile yeni harita baslangicina (<0.30m) atlandiysa
        if (has_pose_) {
            const float prev_norm = last_raw_pose_.norm();
            const float curr_norm = raw_pos.norm();
            const float step_jump = (raw_pos - last_raw_pose_).norm();
            const bool origin_snap =
                (prev_norm > reset_min_prev_dist_ && curr_norm < reset_origin_radius_);
            const bool large_jump_to_origin =
                (step_jump > pose_jump_reset_threshold_ && curr_norm < (reset_origin_radius_ * 2.0f));
            if (origin_snap || large_jump_to_origin) {
                resetMapState("ORB-SLAM3 Tracking Reset (poz orijine sifirlandi)", false);
            }
        }

        last_raw_pose_ = raw_pos;
        current_pose_ = transformPoint(raw_pos);

        const Eigen::Matrix3f R_flu = computeFluRotation(q);
        current_forward_ = R_flu.col(0).normalized();  // +X ileri
        current_left_ = R_flu.col(1).normalized();     // +Y sol
        current_up_ = R_flu.col(2).normalized();       // +Z yukari

        if (convert_optical_to_flu_) {
            raw_forward_ = (q * Eigen::Vector3f(0.0f, 0.0f, 1.0f)).normalized();
        } else {
            raw_forward_ = current_forward_;
        }

        has_pose_ = true;

        if (publish_scaled_pose_) {
            geometry_msgs::msg::PoseStamped scaled_msg = *msg;
            scaled_msg.header.frame_id = map_frame_;
            scaled_msg.pose.position.x = current_pose_.x();
            scaled_msg.pose.position.y = current_pose_.y();
            scaled_msg.pose.position.z = current_pose_.z();
            if (convert_optical_to_flu_) {
                Eigen::Quaternionf q_flu(R_flu);
                q_flu.normalize();
                scaled_msg.pose.orientation.x = q_flu.x();
                scaled_msg.pose.orientation.y = q_flu.y();
                scaled_msg.pose.orientation.z = q_flu.z();
                scaled_msg.pose.orientation.w = q_flu.w();
            }
            scaled_pose_pub_->publish(scaled_msg);
        }

        publishObstacleClearance(msg->header.stamp);
    }

    // Monokuler ORB-SLAM3 baslangic olcegini sahne budanmis (trimmed) medyan derinliginden tahmin et
    void calibrateMonocularScale(const sensor_msgs::msg::PointCloud2 &msg)
    {
        std::vector<float> all_dists;
        std::vector<float> forward_dists;
        const size_t n_est = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
        all_dists.reserve(n_est);
        forward_dists.reserve(n_est);

        sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");

        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
            Eigen::Vector3f p(*iter_x, *iter_y, *iter_z);
            if (!p.allFinite()) continue;
            Eigen::Vector3f diff = p - last_raw_pose_;
            float d = diff.norm();
            if (d > 1e-4f && std::isfinite(d)) {
                all_dists.push_back(d);
                if (diff.dot(raw_forward_) > 0.0f) {
                    forward_dists.push_back(d);
                }
            }
        }

        std::vector<float> &dists = (forward_dists.size() >= 15) ? forward_dists : all_dists;
        if (dists.size() < 15) {
            return;
        }

        std::sort(dists.begin(), dists.end());
        // %10 alt ve ust uc degerleri (outlier) budayarak medyan hesapla
        const size_t trim = dists.size() / 10;
        const size_t lo = trim;
        const size_t hi = dists.size() - trim;
        const size_t mid = lo + (hi - lo) / 2;
        const float median_slam_depth = dists[mid];

        // Eger medyan derinlik zaten ic mekan metrik araligindaysa ([metric_depth_min_, metric_depth_max_]),
        // cift olcekleme yapma (scale = 1.0)
        if (median_slam_depth >= metric_depth_min_ && median_slam_depth <= metric_depth_max_) {
            scale_ = 1.0f;
            scale_calibrated_ = true;
            publishEstimatedScale(scale_);
            RCLCPP_INFO(this->get_logger(),
                "Gelen nokta bulutu zaten metrik olcekte (Medyan Derinlik: %.2f m in [%.2f, %.2f]) -> scale=1.0.",
                median_slam_depth, metric_depth_min_, metric_depth_max_);
            return;
        }

        if (median_slam_depth > 1e-3f) {
            scale_ = std::clamp(target_median_depth_ / median_slam_depth, 0.05f, 25.0f);
            scale_calibrated_ = true;
            current_pose_ = transformPoint(last_raw_pose_);
            publishEstimatedScale(scale_);

            RCLCPP_INFO(this->get_logger(),
                "Monokuler SLAM Olcek Kalibrasyonu Tamamlandi! Ham Medyan Derinlik: %.3f -> Hedef: %.2f m | "
                "Hesaplanan Olcek Carpani (scale): %.4f",
                median_slam_depth, target_median_depth_, scale_);
        }
    }

    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        if (!has_pose_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "SLAM pose henuz gelmedi, nokta bulutu islenmek icin bekleniyor...");
            return;
        }

        if (slam_tracking_lost_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "SLAM tracking LOST durumunda; bozuk nokta bulutu entegrasyonu atlandi.");
            return;
        }

        // Ilk gecerli harita geldiginde monokuler SLAM olcegini otomatik kalibre et
        if (!scale_calibrated_) {
            calibrateMonocularScale(*msg);
        }

        const float metric_to_map = align_with_slam_pose_ ? (1.0f / std::max(scale_, 1e-3f)) : 1.0f;

        const float eff_min_range = static_cast<float>(min_range_) * metric_to_map;
        const float eff_max_range = static_cast<float>(max_range_) * metric_to_map;
        const float eff_max_raycast = static_cast<float>(max_raycast_range_) * metric_to_map;
        const float eff_min_z = static_cast<float>(min_z_) * metric_to_map;
        const float eff_max_z = static_cast<float>(max_z_) * metric_to_map;
        const float eff_outlier_radius = static_cast<float>(outlier_radius_) * metric_to_map;
        const float eff_occlusion_margin = static_cast<float>(occlusion_margin_) * metric_to_map;

        // 1. Noktalari oku, koordinat/olcek uygula, mesafe ve yukseklik filtresinden gecir
        std::vector<Eigen::Vector3f> candidates;
        candidates.reserve(static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height));

        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

        const float min_r2 = eff_min_range * eff_min_range;
        const float max_r2 = eff_max_range * eff_max_range;

        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
        {
            Eigen::Vector3f raw_pt(*iter_x, *iter_y, *iter_z);
            if (!raw_pt.allFinite()) continue;

            Eigen::Vector3f pt = transformPoint(raw_pt);
            Eigen::Vector3f rel = pt - current_pose_;

            float z_val = relative_z_filter_ ? rel.z() : pt.z();
            if (z_val < eff_min_z || z_val > eff_max_z) continue;

            float dist2 = rel.squaredNorm();
            if (dist2 < min_r2 || dist2 > max_r2) continue;

            candidates.push_back(pt);
        }

        if (candidates.empty()) {
            // Yeni aday nokta olmasa bile mevcut Octree doluysa harita/frontier yayinini surdur
            if (octree_->getNumLeafNodes() > 0) {
                publishOctomapAndMarkers(msg->header.stamp);
                publishObstacleClearance(msg->header.stamp);
                publishFrontiers(msg->header.stamp);
            }
            return;
        }

        // 2. Adaptif 3B Voxel-Grid Komsuluk Filtresi (Seyrek gercek Tello baslangicinda min_neighbors=1)
        std::vector<Eigen::Vector3f> filtered_points;
        filtered_points.reserve(candidates.size());

        const int effective_min_neighbors =
            (static_cast<int>(candidates.size()) < sparse_cloud_threshold_)
                ? std::min(min_neighbors_, 1)
                : min_neighbors_;

        if (effective_min_neighbors <= 0 || eff_outlier_radius <= 0.0f) {
            filtered_points = std::move(candidates);
        } else {
            const float cell_size = eff_outlier_radius;
            const float inv_cell = 1.0f / cell_size;
            const float radius2 = cell_size * cell_size;

            std::unordered_map<VoxelIndex, std::vector<size_t>, VoxelIndexHash> grid;
            grid.reserve(candidates.size());

            for (size_t i = 0; i < candidates.size(); ++i) {
                VoxelIndex idx{
                    static_cast<int>(std::floor(candidates[i].x() * inv_cell)),
                    static_cast<int>(std::floor(candidates[i].y() * inv_cell)),
                    static_cast<int>(std::floor(candidates[i].z() * inv_cell))
                };
                grid[idx].push_back(i);
            }

            for (size_t i = 0; i < candidates.size(); ++i) {
                const auto &pt = candidates[i];
                VoxelIndex base{
                    static_cast<int>(std::floor(pt.x() * inv_cell)),
                    static_cast<int>(std::floor(pt.y() * inv_cell)),
                    static_cast<int>(std::floor(pt.z() * inv_cell))
                };

                int neighbors = 0;
                for (int dx = -1; dx <= 1 && neighbors < effective_min_neighbors; ++dx) {
                    for (int dy = -1; dy <= 1 && neighbors < effective_min_neighbors; ++dy) {
                        for (int dz = -1; dz <= 1 && neighbors < effective_min_neighbors; ++dz) {
                            auto it = grid.find(VoxelIndex{base.x + dx, base.y + dy, base.z + dz});
                            if (it == grid.end()) continue;
                            for (size_t j : it->second) {
                                if (i == j) continue;
                                if ((pt - candidates[j]).squaredNorm() <= radius2) {
                                    neighbors++;
                                    if (neighbors >= effective_min_neighbors) break;
                                }
                            }
                        }
                    }
                }

                if (neighbors >= effective_min_neighbors) {
                    filtered_points.push_back(pt);
                }
            }
        }

        if (filtered_points.empty()) {
            if (octree_->getNumLeafNodes() > 0) {
                publishOctomapAndMarkers(msg->header.stamp);
                publishObstacleClearance(msg->header.stamp);
                publishFrontiers(msg->header.stamp);
            }
            return;
        }

        publishPointCloud(filtered_cloud_pub_, filtered_points, msg->header.stamp);

        // 3. FOV + Acisal Okluzyon Korumali Raycasting
        // orb_slam_node tum gecmis harita noktalarini gonderdigi icin, yalnizca kameranin aktif
        // gorus konisindeki ve on plandaki bir yuzey tarafindan perdelenmeyen noktalara isin atilir.
        const float half_fov_rad = static_cast<float>(std::clamp(raycast_fov_deg_, 20.0, 360.0)) * 0.5f * kDegToRad;
        const float cos_half_fov = std::cos(half_fov_rad);
        const float bin_rad = static_cast<float>(angular_bin_deg_) * kDegToRad;
        const float inv_bin_rad = 1.0f / bin_rad;

        struct RaySample
        {
            Eigen::Vector3f pt;
            float dist;
            AngularBin bin;
        };

        std::vector<RaySample> fov_samples;
        fov_samples.reserve(filtered_points.size());
        std::unordered_map<AngularBin, float, AngularBinHash> min_bin_depth;
        if (use_occlusion_filter_) {
            min_bin_depth.reserve(filtered_points.size());
        }

        for (const auto &pt : filtered_points) {
            const Eigen::Vector3f rel = pt - current_pose_;
            const float dist = rel.norm();
            if (dist < eff_min_range) continue;

            const float x_fwd = rel.dot(current_forward_);
            if (use_fov_filter_ && half_fov_rad < 3.13f) {
                if ((x_fwd / dist) < cos_half_fov) {
                    continue;
                }
            }

            const float y_left = rel.dot(current_left_);
            const float z_up = rel.dot(current_up_);
            const float az = std::atan2(y_left, x_fwd);
            const float el = std::asin(std::clamp(z_up / dist, -1.0f, 1.0f));
            const AngularBin bin{
                static_cast<int>(std::floor(az * inv_bin_rad)),
                static_cast<int>(std::floor(el * inv_bin_rad))
            };

            if (use_occlusion_filter_) {
                auto it = min_bin_depth.find(bin);
                if (it == min_bin_depth.end() || dist < it->second) {
                    min_bin_depth[bin] = dist;
                }
            }
            fov_samples.push_back(RaySample{pt, dist, bin});
        }

        octomap::Pointcloud octo_cloud;
        octo_cloud.reserve(fov_samples.size());
        for (const auto &s : fov_samples) {
            if (use_occlusion_filter_) {
                const float front_dist = min_bin_depth[s.bin];
                if (s.dist > front_dist + eff_occlusion_margin) {
                    continue;
                }
            }
            octo_cloud.push_back(s.pt.x(), s.pt.y(), s.pt.z());
        }

        if (octo_cloud.size() > 0) {
            octomap::point3d sensor_origin(current_pose_.x(), current_pose_.y(), current_pose_.z());
            // discretize=true ayni voksele dusen coklu ORB noktalarini birlestirir (hiz + dengeli log-odds)
            octree_->insertPointCloud(octo_cloud, sensor_origin, eff_max_raycast, false, true);
            octree_->updateInnerOccupancy();
            has_mapped_once_ = true;
        }

        // 4. Harita Ciktilarini Yayinla
        publishOctomapAndMarkers(msg->header.stamp);
        publishObstacleClearance(msg->header.stamp);
        publishFrontiers(msg->header.stamp);
    }

    void publishPointCloud(
        const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pub,
        const std::vector<Eigen::Vector3f> &points,
        const builtin_interfaces::msg::Time &stamp)
    {
        sensor_msgs::msg::PointCloud2 cloud_msg;
        cloud_msg.header.stamp = stamp;
        cloud_msg.header.frame_id = map_frame_;
        cloud_msg.height = 1;
        cloud_msg.is_dense = true;
        cloud_msg.is_bigendian = false;

        sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(points.size());

        sensor_msgs::PointCloud2Iterator<float> out_x(cloud_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> out_y(cloud_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> out_z(cloud_msg, "z");

        for (const auto &pt : points) {
            *out_x = pt.x();
            *out_y = pt.y();
            *out_z = pt.z();
            ++out_x; ++out_y; ++out_z;
        }
        cloud_msg.width = static_cast<uint32_t>(points.size());
        pub->publish(cloud_msg);
    }

    void publishOctomapAndMarkers(const builtin_interfaces::msg::Time &stamp)
    {
        octomap_msgs::msg::Octomap octomap_msg;
        octomap_msg.header.stamp = stamp;
        octomap_msg.header.frame_id = map_frame_;
        if (octomap_msgs::binaryMapToMsg(*octree_, octomap_msg)) {
            octomap_pub_->publish(octomap_msg);
        }

        visualization_msgs::msg::Marker cubes;
        cubes.header.stamp = stamp;
        cubes.header.frame_id = map_frame_;
        cubes.ns = "occupied_voxels";
        cubes.id = 0;
        cubes.type = visualization_msgs::msg::Marker::CUBE_LIST;
        cubes.action = visualization_msgs::msg::Marker::ADD;
        cubes.scale.x = resolution_;
        cubes.scale.y = resolution_;
        cubes.scale.z = resolution_;
        cubes.pose.orientation.w = 1.0;

        std::vector<Eigen::Vector3f> occupied_centers;
        float z_low = std::numeric_limits<float>::max();
        float z_high = std::numeric_limits<float>::lowest();

        for (auto it = octree_->begin_leafs(), end = octree_->end_leafs(); it != end; ++it)
        {
            if (octree_->isNodeOccupied(*it))
            {
                float x = static_cast<float>(it.getX());
                float y = static_cast<float>(it.getY());
                float z = static_cast<float>(it.getZ());
                occupied_centers.emplace_back(x, y, z);
                z_low = std::min(z_low, z);
                z_high = std::max(z_high, z);
            }
        }

        if (occupied_centers.empty()) {
            return;
        }

        const float z_span = std::max(0.5f, z_high - z_low);
        cubes.points.reserve(occupied_centers.size());
        cubes.colors.reserve(occupied_centers.size());

        for (const auto &pt : occupied_centers)
        {
            geometry_msgs::msg::Point p;
            p.x = pt.x();
            p.y = pt.y();
            p.z = pt.z();
            cubes.points.push_back(p);

            std_msgs::msg::ColorRGBA color;
            float norm_z = std::clamp((pt.z() - z_low) / z_span, 0.0f, 1.0f);
            color.r = norm_z;
            color.g = 1.0f - std::abs(norm_z - 0.5f) * 2.0f;
            color.b = 1.0f - norm_z;
            color.a = 0.85f;
            cubes.colors.push_back(color);
        }

        visualization_msgs::msg::MarkerArray marker_array;
        marker_array.markers.push_back(cubes);
        occupied_markers_pub_->publish(marker_array);

        // ARCHITECTURE_AND_RULES.md C.1: /global_map/pointcloud
        publishPointCloud(global_map_pub_, occupied_centers, stamp);
    }

    void publishObstacleClearance(const builtin_interfaces::msg::Time &stamp)
    {
        if (!has_pose_) return;

        const float metric_to_map = align_with_slam_pose_ ? (1.0f / std::max(scale_, 1e-3f)) : 1.0f;
        const float r = static_cast<float>(safety_check_radius_) * metric_to_map;
        const float safe_r = static_cast<float>(drone_safety_radius_) * metric_to_map;

        octomap::point3d min_bbx(current_pose_.x() - r, current_pose_.y() - r, current_pose_.z() - r);
        octomap::point3d max_bbx(current_pose_.x() + r, current_pose_.y() + r, current_pose_.z() + r);

        float min_dist2 = std::numeric_limits<float>::max();
        Eigen::Vector3f closest_vec(0.0f, 0.0f, 0.0f);
        bool found_obstacle = false;

        for (auto it = octree_->begin_leafs_bbx(min_bbx, max_bbx), end = octree_->end_leafs_bbx();
             it != end; ++it)
        {
            if (octree_->isNodeOccupied(*it))
            {
                Eigen::Vector3f voxel_pos(
                    static_cast<float>(it.getX()),
                    static_cast<float>(it.getY()),
                    static_cast<float>(it.getZ()));
                Eigen::Vector3f diff = voxel_pos - current_pose_;
                float d2 = diff.squaredNorm();
                if (d2 < min_dist2) {
                    min_dist2 = d2;
                    closest_vec = diff;
                    found_obstacle = true;
                }
            }
        }

        if (found_obstacle) {
            Eigen::Vector3f metric_vec = align_with_slam_pose_ ? (closest_vec * scale_) : closest_vec;
            geometry_msgs::msg::Vector3Stamped vec_msg;
            vec_msg.header.stamp = stamp;
            vec_msg.header.frame_id = map_frame_;
            vec_msg.vector.x = metric_vec.x();
            vec_msg.vector.y = metric_vec.y();
            vec_msg.vector.z = metric_vec.z();
            closest_obstacle_pub_->publish(vec_msg);
        }

        std_msgs::msg::Bool warn_msg;
        warn_msg.data = found_obstacle && (min_dist2 <= (safe_r * safe_r));
        collision_warn_pub_->publish(warn_msg);
    }

    VoxelIndex toVoxelIndex(const Eigen::Vector3f &pt) const
    {
        const float inv_res = static_cast<float>(1.0 / resolution_);
        return VoxelIndex{
            static_cast<int>(std::lround(pt.x() * inv_res)),
            static_cast<int>(std::lround(pt.y() * inv_res)),
            static_cast<int>(std::lround(pt.z() * inv_res))
        };
    }

    Eigen::Vector3f selectClusterRepresentative(const std::vector<Eigen::Vector3f> &cluster) const
    {
        Eigen::Vector3f mean = Eigen::Vector3f::Zero();
        for (const auto &p : cluster) {
            mean += p;
        }
        mean /= static_cast<float>(cluster.size());

        // Hedef noktanin kesinlikle bilinen serbest (Free) bir vokselde kalmasi icin
        // aritmetik merkeze en yakin kume uyesini (medoid) sec
        float best_d2 = std::numeric_limits<float>::max();
        Eigen::Vector3f best_pt = cluster.front();
        for (const auto &p : cluster) {
            float d2 = (p - mean).squaredNorm();
            if (d2 < best_d2) {
                best_d2 = d2;
                best_pt = p;
            }
        }
        return best_pt;
    }

    // Yatay kesif sinirindaki (Free <-> Unknown) vokselleri cikar, duvar dibi/tavan gurultusunu ele ve 3B kumele
    void publishFrontiers(const builtin_interfaces::msg::Time &stamp)
    {
        const double step = resolution_;
        // Yalnizca 4 yatay komsuluk (+X, -X, +Y, -Y) kontrol edilir:
        // One bakan monokuler kameranin ust/alt gorus konisi siniri (+Z/-Z) her zaman Unknown
        // kaldigi icin dikey komsuluk kontrolu kesfedilmis odanin tavan/tabanini sahte frontier yapar.
        const double horiz_dirs[4][3] = {
            { step, 0.0, 0.0}, {-step, 0.0, 0.0},
            {0.0,  step, 0.0}, {0.0, -step, 0.0}
        };

        const float metric_to_map = align_with_slam_pose_ ? (1.0f / std::max(scale_, 1e-3f)) : 1.0f;
        const float search_r = static_cast<float>(frontier_search_radius_) * metric_to_map;
        const float min_dist = static_cast<float>(frontier_min_distance_) * metric_to_map;
        const float clearance = static_cast<float>(frontier_obstacle_clearance_) * metric_to_map;
        const float f_min_z = static_cast<float>(frontier_min_z_) * metric_to_map;
        const float f_max_z = static_cast<float>(frontier_max_z_) * metric_to_map;

        const float search_r2 = search_r * search_r;
        const float min_dist2 = min_dist * min_dist;
        const float clearance2 = clearance * clearance;

        const octomap::point3d min_bbx(
            current_pose_.x() - search_r - clearance,
            current_pose_.y() - search_r - clearance,
            current_pose_.z() + f_min_z - clearance);
        const octomap::point3d max_bbx(
            current_pose_.x() + search_r + clearance,
            current_pose_.y() + search_r + clearance,
            current_pose_.z() + f_max_z + clearance);

        // Engel mesafesi kontrolu icin arama bolgesindeki dolu vokselleri hizli uzamsal tabloya indeksle
        std::unordered_map<VoxelIndex, std::vector<Eigen::Vector3f>, VoxelIndexHash> occ_grid;
        const float occ_cell = std::max(clearance, static_cast<float>(resolution_));
        const float inv_occ_cell = 1.0f / occ_cell;

        std::vector<Eigen::Vector3f> raw_candidates;
        for (auto it = octree_->begin_leafs_bbx(min_bbx, max_bbx), end = octree_->end_leafs_bbx();
             it != end; ++it)
        {
            const float x = static_cast<float>(it.getX());
            const float y = static_cast<float>(it.getY());
            const float z = static_cast<float>(it.getZ());
            const Eigen::Vector3f pt(x, y, z);

            if (octree_->isNodeOccupied(*it)) {
                if (clearance > 0.0f) {
                    VoxelIndex cidx{
                        static_cast<int>(std::floor(x * inv_occ_cell)),
                        static_cast<int>(std::floor(y * inv_occ_cell)),
                        static_cast<int>(std::floor(z * inv_occ_cell))
                    };
                    occ_grid[cidx].push_back(pt);
                }
                continue;
            }

            // Ucus irtifa dilimi ve menzil kontrolu
            const Eigen::Vector3f rel = pt - current_pose_;
            if (rel.z() < f_min_z || rel.z() > f_max_z) continue;
            const float d2 = rel.squaredNorm();
            if (d2 < min_dist2 || d2 > search_r2) continue;

            bool borders_unknown = false;
            for (int d = 0; d < 4; ++d) {
                octomap::OcTreeNode *neighbor = octree_->search(
                    static_cast<double>(x) + horiz_dirs[d][0],
                    static_cast<double>(y) + horiz_dirs[d][1],
                    static_cast<double>(z) + horiz_dirs[d][2]);
                if (neighbor == nullptr) {
                    borders_unknown = true;
                    break;
                }
            }
            if (borders_unknown) {
                raw_candidates.push_back(pt);
            }
        }

        // Dolu duvarlara cok yapisik olan (veya duvar catlagindaki) aday vokselleri ele
        std::unordered_map<VoxelIndex, Eigen::Vector3f, VoxelIndexHash> candidate_voxels;
        candidate_voxels.reserve(raw_candidates.size());

        for (const auto &pt : raw_candidates) {
            bool near_obstacle = false;
            if (clearance > 0.0f && !occ_grid.empty()) {
                const VoxelIndex base{
                    static_cast<int>(std::floor(pt.x() * inv_occ_cell)),
                    static_cast<int>(std::floor(pt.y() * inv_occ_cell)),
                    static_cast<int>(std::floor(pt.z() * inv_occ_cell))
                };
                for (int dx = -1; dx <= 1 && !near_obstacle; ++dx) {
                    for (int dy = -1; dy <= 1 && !near_obstacle; ++dy) {
                        for (int dz = -1; dz <= 1 && !near_obstacle; ++dz) {
                            auto oit = occ_grid.find(VoxelIndex{base.x + dx, base.y + dy, base.z + dz});
                            if (oit == occ_grid.end()) continue;
                            for (const auto &occ_pt : oit->second) {
                                if ((pt - occ_pt).squaredNorm() <= clearance2) {
                                    near_obstacle = true;
                                    break;
                                }
                            }
                        }
                    }
                }
            }
            if (!near_obstacle) {
                candidate_voxels[toVoxelIndex(pt)] = pt;
            }
        }

        // 26-baglantili 3B bagli bilesen kumelemesi (BFS)
        const int eff_min_cluster =
            (candidate_voxels.size() < 12) ? std::min(min_frontier_cluster_size_, 2) : min_frontier_cluster_size_;
        const float max_span = static_cast<float>(max_frontier_cluster_span_) * metric_to_map;
        const float inv_span = 1.0f / std::max(max_span, 0.25f);

        std::unordered_set<VoxelIndex, VoxelIndexHash> visited;
        visited.reserve(candidate_voxels.size());

        struct ScoredCluster
        {
            Eigen::Vector3f representative;
            size_t size;
        };
        std::vector<ScoredCluster> clusters;

        for (const auto &kv : candidate_voxels) {
            if (visited.count(kv.first) > 0) continue;

            std::vector<Eigen::Vector3f> component;
            std::queue<VoxelIndex> q;
            q.push(kv.first);
            visited.insert(kv.first);

            Eigen::Vector3f bmin = kv.second;
            Eigen::Vector3f bmax = kv.second;

            while (!q.empty()) {
                const VoxelIndex cur = q.front();
                q.pop();
                const Eigen::Vector3f &pt = candidate_voxels[cur];
                component.push_back(pt);
                bmin = bmin.cwiseMin(pt);
                bmax = bmax.cwiseMax(pt);

                for (int dx = -1; dx <= 1; ++dx) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dz = -1; dz <= 1; ++dz) {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            VoxelIndex nb{cur.x + dx, cur.y + dy, cur.z + dz};
                            if (visited.count(nb) == 0 && candidate_voxels.count(nb) > 0) {
                                visited.insert(nb);
                                q.push(nb);
                            }
                        }
                    }
                }
            }

            if (static_cast<int>(component.size()) < eff_min_cluster) {
                continue;
            }

            // Genis acikliklari (max_frontier_cluster_span ustu) alt bolgelere bol ki tek noktaya cokmesin
            if ((bmax - bmin).norm() > max_span) {
                std::unordered_map<VoxelIndex, std::vector<Eigen::Vector3f>, VoxelIndexHash> sub_bins;
                for (const auto &p : component) {
                    VoxelIndex sb{
                        static_cast<int>(std::floor(p.x() * inv_span)),
                        static_cast<int>(std::floor(p.y() * inv_span)),
                        static_cast<int>(std::floor(p.z() * inv_span))
                    };
                    sub_bins[sb].push_back(p);
                }
                for (const auto &sub_kv : sub_bins) {
                    if (static_cast<int>(sub_kv.second.size()) >= std::max(2, eff_min_cluster / 2)) {
                        clusters.push_back(ScoredCluster{
                            selectClusterRepresentative(sub_kv.second),
                            sub_kv.second.size()
                        });
                    }
                }
            } else {
                clusters.push_back(ScoredCluster{
                    selectClusterRepresentative(component),
                    component.size()
                });
            }
        }

        std::sort(clusters.begin(), clusters.end(),
            [](const ScoredCluster &a, const ScoredCluster &b) {
                return a.size > b.size;
            });
        if (static_cast<int>(clusters.size()) > max_frontier_clusters_) {
            clusters.resize(static_cast<size_t>(max_frontier_clusters_));
        }

        std::vector<Eigen::Vector3f> frontiers;
        frontiers.reserve(clusters.size());
        for (const auto &c : clusters) {
            frontiers.push_back(c.representative);
        }

        publishPointCloud(frontier_cloud_pub_, frontiers, stamp);

        if (frontiers.empty()) {
            visualization_msgs::msg::Marker clear_marker;
            clear_marker.header.stamp = stamp;
            clear_marker.header.frame_id = map_frame_;
            clear_marker.ns = "frontiers";
            clear_marker.id = 0;
            clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
            frontier_marker_pub_->publish(clear_marker);

            visualization_msgs::msg::MarkerArray empty_array;
            autopilot_frontiers_pub_->publish(empty_array);
            return;
        }

        visualization_msgs::msg::Marker frontier_marker;
        frontier_marker.header.stamp = stamp;
        frontier_marker.header.frame_id = map_frame_;
        frontier_marker.ns = "frontiers";
        frontier_marker.id = 0;
        frontier_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        frontier_marker.action = visualization_msgs::msg::Marker::ADD;
        frontier_marker.scale.x = resolution_ * 2.2;
        frontier_marker.scale.y = resolution_ * 2.2;
        frontier_marker.scale.z = resolution_ * 2.2;
        frontier_marker.pose.orientation.w = 1.0;
        frontier_marker.color.r = 1.0f;
        frontier_marker.color.g = 0.85f;
        frontier_marker.color.b = 0.0f;
        frontier_marker.color.a = 0.85f;

        frontier_marker.points.reserve(frontiers.size());
        for (const auto &pt : frontiers) {
            geometry_msgs::msg::Point p;
            p.x = pt.x();
            p.y = pt.y();
            p.z = pt.z();
            frontier_marker.points.push_back(p);
        }
        frontier_marker_pub_->publish(frontier_marker);

        // ARCHITECTURE_AND_RULES.md D.2: /autopilot/frontiers (MarkerArray)
        visualization_msgs::msg::MarkerArray frontier_array;
        frontier_array.markers.push_back(frontier_marker);
        autopilot_frontiers_pub_->publish(frontier_array);
    }

    int drone_id_ = 1;
    std::unique_ptr<octomap::OcTree> octree_;
    std::string map_frame_;
    bool convert_optical_to_flu_ = false;
    float initial_scale_ = 1.0f;
    float scale_ = 1.0f;
    bool auto_scale_ = true;
    bool scale_calibrated_ = false;
    bool upstream_scale_active_ = false;
    float last_upstream_scale_ = 1.0f;
    float target_median_depth_ = 2.0f;
    float metric_depth_min_ = 0.5f;
    float metric_depth_max_ = 6.0f;
    bool publish_scaled_pose_ = true;
    bool align_with_slam_pose_ = false;

    double resolution_ = 0.08;
    double min_range_ = 0.25;
    double max_range_ = 8.0;
    double max_raycast_range_ = 4.5;
    bool relative_z_filter_ = true;
    double min_z_ = -3.0;
    double max_z_ = 3.0;
    double outlier_radius_ = 0.45;
    int min_neighbors_ = 2;
    int sparse_cloud_threshold_ = 80;
    bool use_fov_filter_ = true;
    double raycast_fov_deg_ = 110.0;
    bool use_occlusion_filter_ = true;
    double angular_bin_deg_ = 3.0;
    double occlusion_margin_ = 0.35;

    double safety_check_radius_ = 1.5;
    double drone_safety_radius_ = 0.30;
    double frontier_min_z_ = -0.60;
    double frontier_max_z_ = 0.80;
    double frontier_search_radius_ = 6.5;
    double frontier_min_distance_ = 0.35;
    double frontier_obstacle_clearance_ = 0.18;
    int min_frontier_cluster_size_ = 4;
    double max_frontier_cluster_span_ = 1.60;
    int max_frontier_clusters_ = 32;

    float reset_min_prev_dist_ = 0.60f;
    float reset_origin_radius_ = 0.15f;
    float pose_jump_reset_threshold_ = 1.50f;

    Eigen::Vector3f last_raw_pose_{0.0f, 0.0f, 0.0f};
    Eigen::Vector3f current_pose_{0.0f, 0.0f, 0.0f};
    Eigen::Vector3f current_forward_{1.0f, 0.0f, 0.0f};
    Eigen::Vector3f current_left_{0.0f, 1.0f, 0.0f};
    Eigen::Vector3f current_up_{0.0f, 0.0f, 1.0f};
    Eigen::Vector3f raw_forward_{1.0f, 0.0f, 0.0f};
    bool has_pose_ = false;
    bool has_mapped_once_ = false;
    bool slam_tracking_lost_ = false;
    std::string last_tracking_state_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr scale_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracking_state_sub_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr scaled_pose_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr estimated_scale_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_pub_;
    rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr octomap_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr occupied_markers_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr closest_obstacle_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr collision_warn_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr frontier_cloud_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr frontier_marker_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr autopilot_frontiers_pub_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_srv_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OctomapMapperNode>());
    rclcpp::shutdown();
    return 0;
}
