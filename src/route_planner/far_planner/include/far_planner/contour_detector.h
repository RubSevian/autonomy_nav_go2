/**
 * @file contour_detector.h
 * @brief Contour detector interfaces, state and value helpers.
 */
#ifndef CONTOUR_DETECTOR_H
#define CONTOUR_DETECTOR_H

#include "utility.h"


/**
 * @brief Contour detect params state and value representation used by this component.
 */
struct ContourDetectParams {
    ContourDetectParams() = default;
    float sensor_range;
    float voxel_dim;
    float kRatio;
    int   kThredValue;
    int   kBlurSize;
    bool  is_save_img;
    std::string img_path;
};

/**
 * @brief Terrain-image contour extraction and conversion back to Cartesian map geometry.
 */
class ContourDetector {
private:
    rclcpp::Node::SharedPtr nh_;
    Point3D odom_pos_;
    cv::Point2f free_odom_resized_;
    ContourDetectParams cd_params_;
    PointCloudPtr new_corners_cloud_;
    cv::Mat img_mat_;
    std::size_t img_counter_;
    std::vector<CVPointStack> refined_contours_;
    std::vector<cv::Vec4i> refined_hierarchy_;
    NavNodePtr odom_node_ptr_;

    int MAT_SIZE, CMAT;
    int MAT_RESIZE, CMAT_RESIZE;
    float DIST_LIMIT;
    float ALIGN_ANGLE_COS;
    float VOXEL_DIM_INV;
    

    /**
     * @brief Update img mat with cloud.
     * @param[in] pc Pc exposing `points`.
     * @param img_mat Img mat value in the representation given by `cv::Mat& img_mat`.
     */
    void UpdateImgMatWithCloud(const PointCloudPtr& pc, cv::Mat& img_mat);

    /**
     * @brief Extract contour from img.
     * @param[in] img Img value in the representation given by `const cv::Mat& img`.
     * @param img_contours Img contours geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param realworld_contour Realworld contour geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void ExtractContourFromImg(const cv::Mat& img,
                               std::vector<CVPointStack>& img_contours,
                               std::vector<PointStack>& realworld_contour);

    /**
     * @brief Extract refined contours.
     * @param[in] imgIn Img in value in the representation given by `const cv::Mat& imgIn`.
     * @param[in,out] refined_contours Refined contours exposing `resize`.
     */
    void ExtractRefinedContours(const cv::Mat& imgIn,
                                std::vector<CVPointStack>& refined_contours);

    /**
     * @brief Resize the terrain image and apply the configured smoothing filter.
     * @param[in] img Img exposing `convertTo`.
     * @param Rimg Rimg value in the representation given by `cv::Mat& Rimg`.
     */
    void ResizeAndBlurImg(const cv::Mat& img, cv::Mat& Rimg);

    /**
     * @brief Convert contours to real world.
     * @param[in] ori_contours Ori contours geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in,out] realWorld_contours Real world contours exposing `resize`.
     */
    void ConvertContoursToRealWorld(const std::vector<CVPointStack>& ori_contours,
                                    std::vector<PointStack>& realWorld_contours);

    /**
     * @brief Filter image contours using their topology and nesting relationships.
     * @param[in,out] contoursInOut Contours in out geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void TopoFilterContours(std::vector<CVPointStack>& contoursInOut);

    /**
     * @brief Remove contour vertices that are too close to their adjacent samples.
     * @param[in,out] contoursInOut Contours in out geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void AdjecentDistanceFilter(std::vector<CVPointStack>& contoursInOut);

    /* inline functions */
    /**
     * @brief /* inline functions.
     * @param[in] odom_node_ptr Odom node ptr exposing `position`.
     */
    inline void UpdateOdom(const NavNodePtr& odom_node_ptr) {
        odom_pos_ = odom_node_ptr->position;
        odom_node_ptr_ = odom_node_ptr;
        free_odom_resized_ = ConvertPoint3DToCVPoint(FARUtil::free_odom_p, odom_pos_, true);
    }

    /**
     * @brief Convert cv to point3 d vector.
     * @param[in] cv_vec Cv vec geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in,out] p_vec P vec exposing `resize`.
     * @param[in] is_resized_img Whether is resized img is selected for this operation.
     */
    inline void ConvertCVToPoint3DVector(const CVPointStack& cv_vec,
                                         PointStack& p_vec,
                                         const bool& is_resized_img) {
        const std::size_t vec_size = cv_vec.size();
        p_vec.clear(), p_vec.resize(vec_size);
        for (std::size_t i=0; i<vec_size; i++) {
            cv::Point2f cv_p = cv_vec[i];
            Point3D p = ConvertCVPointToPoint3D(cv_p, odom_pos_, is_resized_img);
            p_vec[i] = p;
        }
    }

    /**
     * @brief Remove wall connection.
     * @param[in] contour Contour geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] add_p Add p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param refined_idx Refined idx value in the representation given by `std::size_t&
     *   refined_idx`.
     */
    inline void RemoveWallConnection(const CVPointStack& contour,
                                     const cv::Point2f& add_p,
                                     std::size_t& refined_idx)
    {
        if (refined_idx < 2) return;
        if (!IsPrevWallVertex(contour[refined_idx-2], contour[refined_idx-1], add_p)) {
            return;
        } else {
            -- refined_idx;
            RemoveWallConnection(contour, add_p, refined_idx);
        }
    }

    /**
     * @brief Collect the contour indices nested below the selected hierarchy entry.
     * @param[in] hierarchy Hierarchy elements in the ordering required by the declared container
     *   type.
     * @param[in] high_idx High idx value in the representation given by `const std::size_t&
     *   high_idx`.
     * @param internal_idxs Internal idxs value in the representation given by
     *   `std::unordered_set<int>& internal_idxs`.
     */
    inline void InternalContoursIdxs(const std::vector<cv::Vec4i>& hierarchy,
                                     const std::size_t& high_idx,
                                     std::unordered_set<int>& internal_idxs)
    {
        if (hierarchy[high_idx][2] == -1) return;
        SameAndLowLevelIdxs(hierarchy, hierarchy[high_idx][2], internal_idxs);
    }

    /**
     * @brief Collect contour indices at the selected hierarchy level and its descendants.
     * @param[in] hierarchy Hierarchy elements in the ordering required by the declared container
     *   type.
     * @param[in] cur_idx Cur idx value in the representation given by `const std::size_t& cur_idx`.
     * @param[in,out] remove_idxs Remove idxs exposing `insert`.
     */
    inline void SameAndLowLevelIdxs(const std::vector<cv::Vec4i>& hierarchy,
                                    const std::size_t& cur_idx,
                                    std::unordered_set<int>& remove_idxs)
    {
        if (int(cur_idx) == -1) return;
        int next_idx = cur_idx;
        while (next_idx != -1) {
            remove_idxs.insert(next_idx);
            SameAndLowLevelIdxs(hierarchy, hierarchy[next_idx][2], remove_idxs);
            next_idx = hierarchy[next_idx][0];
        }
    }

    /**
     * @brief Convert point3 d to cv point.
     * @param[in] p P geometry in the coordinate system of the other supplied geometry values.
     * @param[in] c_pos C pos geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] is_resized_img Whether is resized img is selected for this operation.
     * @return Current `cv_p` value.
     */
    template <typename Point>
    inline cv::Point2f ConvertPoint3DToCVPoint(const Point& p, 
                                               const Point3D& c_pos,
                                               const bool& is_resized_img=false) {
        cv::Point2f cv_p;
        int row_idx, col_idx;
        this->PointToImgSub(p, c_pos, row_idx, col_idx, is_resized_img);
        cv_p.x = col_idx;
        cv_p.y = row_idx;
        return cv_p;
    }


    /**
     * @brief Project a Cartesian point into the terrain-image row and column coordinates.
     * @param[in] posIn Pos in exposing `x`, `y`.
     * @param[in] c_posIn C pos in exposing `x`, `y`.
     * @param[in,out] row_idx Row idx value in the representation given by `int& row_idx`.
     * @param[in,out] col_idx Col idx value in the representation given by `int& col_idx`.
     * @param[in] is_resized_img Whether is resized img is selected for this operation.
     * @param[in] is_crop_idx Whether is crop idx is selected for this operation.
     */
    template <typename Point>
    inline void PointToImgSub(const Point& posIn, const Point3D& c_posIn,
                              int& row_idx, int& col_idx,
                              const bool& is_resized_img=false,
                              const bool& is_crop_idx=true) 
    {
        const float ratio = is_resized_img ? cd_params_.kRatio : 1.0f;
        const int c_idx = is_resized_img ? CMAT_RESIZE : CMAT;
        row_idx = c_idx + (int)std::round((posIn.x - c_posIn.x) * VOXEL_DIM_INV * ratio);
        col_idx = c_idx + (int)std::round((posIn.y - c_posIn.y) * VOXEL_DIM_INV * ratio);
        if (is_crop_idx) {
            CropIdxes(row_idx, col_idx, is_resized_img);
        } 
    }

    /**
     * @brief Crop idxes.
     * @param[in,out] row_idx Row idx value in the representation given by `int& row_idx`.
     * @param[in,out] col_idx Col idx value in the representation given by `int& col_idx`.
     * @param[in] is_resized_img Whether is resized img is selected for this operation.
     */
    inline void CropIdxes(int& row_idx, int& col_idx, const bool& is_resized_img=false) {
        const int max_size = is_resized_img ? MAT_RESIZE : MAT_SIZE;
        row_idx = (int)std::max(std::min(row_idx, max_size-1),0);
        col_idx = (int)std::max(std::min(col_idx, max_size-1),0);
    }

    /**
     * @brief Check whether idxes in img holds for the supplied state.
     * @param row_idx Row idx value checked against `max_size`.
     * @param col_idx Col idx value checked against `max_size`.
     * @param[in] is_resized_img Whether is resized img is selected for this operation.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsIdxesInImg(int& row_idx, int& col_idx, const bool& is_resized_img=false) {
        const int max_size = is_resized_img ? MAT_RESIZE : MAT_SIZE;
        if (row_idx < 0 || row_idx > max_size-1 || col_idx < 0 || col_idx > max_size-1) {
            return false;
        }
        return true;
    }

    /**
     * @brief Reset img mat.
     * @param[in,out] img_mat Img mat exposing `release`.
     */
    inline void ResetImgMat(cv::Mat& img_mat) {
        img_mat.release();
        img_mat = cv::Mat::zeros(MAT_SIZE, MAT_SIZE, CV_32FC1);
    }

    /**
     * @brief Convert cv point to point3 d.
     * @param[in] cv_p Cv p exposing `y`, `x`.
     * @param[in] c_pos C pos exposing `x`, `y`.
     * @param[in] is_resized_img Whether is resized img is selected for this operation.
     * @return Current `p` value.
     */
    inline Point3D ConvertCVPointToPoint3D(const cv::Point2f& cv_p,
                                           const Point3D& c_pos,
                                           const bool& is_resized_img=false) {
        Point3D p;
        const int c_idx = is_resized_img ? CMAT_RESIZE : CMAT;
        const float ratio = is_resized_img ? cd_params_.kRatio : 1.0f;
        p.x = (cv_p.y - c_idx) * cd_params_.voxel_dim / ratio + c_pos.x;
        p.y = (cv_p.x - c_idx) * cd_params_.voxel_dim / ratio + c_pos.y;
        p.z = odom_pos_.z;
        return p;
    }

    /**
     * @brief Save current img.
     * @param[in] img Img exposing `convertTo`.
     */
    inline void SaveCurrentImg(const cv::Mat& img) {
        if (img.empty()) return;
        cv::Mat img_save;
        img.convertTo(img_save, CV_8UC1, 255);
        std::string filename = std::to_string(img_counter_);
        std::string img_name = cd_params_.img_path + filename + ".tiff";
        cv::imwrite(img_name, img_save);
        if (FARUtil::IsDebug) RCLCPP_WARN(nh_->get_logger(), "CD: image save success!");
        img_counter_ ++;
    }

    /**
     * @brief Check whether prev wall vertex holds for the supplied state.
     * @param[in] first_p First p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] mid_p Mid p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @param[in] add_p Add p geometry in the coordinate system of the other supplied geometry
     *   values.
     * @return True when the documented check or admission condition holds; false otherwise.
     */
    inline bool IsPrevWallVertex(const cv::Point2f& first_p,
                                 const cv::Point2f& mid_p,
                                 const cv::Point2f& add_p)
    {
        cv::Point2f diff_p1 = first_p - mid_p;
        cv::Point2f diff_p2 = add_p - mid_p;
        diff_p1 /= std::hypotf(diff_p1.x, diff_p1.y);
        diff_p2 /= std::hypotf(diff_p2.x, diff_p2.y);
        if (abs(diff_p1.dot(diff_p2)) > ALIGN_ANGLE_COS) return true;
        return false;
    }

    /**
     * @brief Copy contours.
     * @param[in] raw_contours Raw contours geometry in the coordinate system of the other supplied
     *   geometry values.
     * @param[in,out] contours Contours exposing `resize`.
     */
    inline void CopyContours(const std::vector<std::vector<cv::Point2i>>& raw_contours,
                             std::vector<std::vector<cv::Point2f>>& contours)
    {
        const std::size_t N = raw_contours.size();
        contours.clear(), contours.resize(N);
        for (std::size_t i=0; i<N; i++) {
            const auto c = raw_contours[i];
            const std::size_t c_size = c.size();
            contours[i].resize(c_size);
            for (std::size_t j=0; j<c.size(); j++) {
                contours[i][j] = (cv::Point2f)c[j];
            }
        }
    }

    /**
     * @brief Convert floating-point contour vertices into rounded pixel coordinates.
     * @param[in] filtered_contours Filtered contours geometry in the coordinate system of the other
     *   supplied geometry values.
     * @param[in,out] round_contours Round contours exposing `resize`.
     */
    inline void RoundContours(const std::vector<std::vector<cv::Point2f>>& filtered_contours,
                              std::vector<std::vector<cv::Point2i>>& round_contours) 
    {
        const std::size_t N = filtered_contours.size();
        round_contours.clear(), round_contours.resize(N);
        for (std::size_t i=0; i<N; i++) {
            const auto c = filtered_contours[i];
            const std::size_t c_size = c.size();
            round_contours[i].resize(c_size);
            for (std::size_t j=0; j<c.size(); j++) {
                round_contours[i][j] = (cv::Point2i)c[j];
            }
        }
    }


public:
    ContourDetector() = default;
    ~ContourDetector() = default;

    /**
     * @brief Initialize configured component state and its middleware or geometry dependencies.
     * @param[in] params Params value in the representation given by `const ContourDetectParams&
     *   params`.
     */
    void Init(const ContourDetectParams& params);

    /**
     * Build terrian occupancy image and extract current terrian contour 
     * @param odom_node_ptr current odom node pointer
     * @param surround_cloud surround obstacle cloud used for updating corner image
     * @param real_world_contour [return] current contour in world frame
    */
    /**
     * @brief Build terrian occupancy image and extract current terrian contour.
     * @param[in] odom_node_ptr Graph node used as odom node ptr in the connectivity or route
     *   calculation.
     * @param[in] surround_cloud Surround cloud geometry in the coordinate system of the other
     *   supplied geometry values.
     * @param realworl_contour Realworl contour geometry in the coordinate system of the other
     *   supplied geometry values.
     */
    void BuildTerrainImgAndExtractContour(const NavNodePtr& odom_node_ptr, 
                                          const PointCloudPtr& surround_cloud,
                                          std::vector<PointStack>& realworl_contour);

    /**
     * Show Corners on Pointcloud projection image
     * @param img_mat pointcloud projection image
     * @param point_vec corners vector detected from cv corner detector
    */
    /**
     * @brief Show Corners on Pointcloud projection image.
     * @param[in] img_mat Unused by this implementation; retained by the declared interface.
     * @param[in] pc Pc exposing `points`.
     */
    void ShowCornerImage(const cv::Mat& img_mat,
                         const PointCloudPtr& pc);
    /* Get Internal Values */
    /**
     * @brief /* Get Internal Values.
     * @return Current `new_corners_cloud_` value.
     */
    const PointCloudPtr GetNewVertices() const { return new_corners_cloud_;};
    /**
     * @brief Read get cloud img mat from the current stored state.
     * @return Current `img_mat_` value.
     */
    const cv::Mat       GetCloudImgMat() const { return img_mat_;};
};

#endif
