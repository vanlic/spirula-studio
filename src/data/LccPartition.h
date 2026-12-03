#pragma once

#include "data/ScenePartition.h"

#include <array>
#include <bitset>
#include <filesystem>
#include <optional>

namespace spirula {

class LccLidarCache {
public:
    void prepare(const std::string& path);
    void retain_full(std::vector<double> xyz);
    const std::vector<double>& sample(const ParsedDataset& ds, const PartitionOptions& opt,
                                      const PartitionLog& log, const std::atomic<bool>* cancel);

private:
    std::string _path;
    std::filesystem::file_time_type _modified{};
    uintmax_t _size = 0;
    std::vector<double> _full;
    std::vector<double> _sample;
    std::array<double, 3> _center{};
    int _limit = 0;
    double _fraction = 0;
};

struct LccFrameProjection {
    int width = 0, height = 0;
    int valid_pixels = 0;
    std::vector<int> pixel_voxel;  // Row-major, -1 for background.
    std::vector<int> part_pixels;
    int sky_valid_pixels = 0;
    std::vector<int> part_sky_pixels;  // -1 when the angle test rejected the pair.
};

constexpr int kLccRasterSize = 128;
using LccRasterMask = std::bitset<kLccRasterSize * kLccRasterSize>;

struct LccProjectionMasks {
    std::vector<std::shared_ptr<const LccRasterMask>> frames;
    std::vector<std::shared_ptr<const LccRasterMask>> apertures;
};

std::array<int, 2> lcc_raster_dimensions(int width, int height);
bool lcc_is_fisheye(int camera_model);
std::vector<uint8_t> lcc_raster_aperture(int width, int height, double cx, double cy, double rx, double ry);

class LccProjectionDebug {
public:
    explicit operator bool() const { return bool(_data); }
    LccFrameProjection project(const ParsedDataset& ds, int64_t camera,
                               const std::atomic<bool>* cancel = nullptr) const;
    const std::vector<int>& voxel_parts(int voxel) const;

private:
    struct Data;
    std::shared_ptr<const Data> _data;
    friend void partition_lcc(const ParsedDataset&, const SparseStats*, ScenePartition&,
                              const PartitionLog&, const std::atomic<bool>*, LccLidarCache*,
                              LccProjectionDebug*, const LccProjectionMasks*);
};

void partition_lcc(const ParsedDataset& ds, const SparseStats* tracks, ScenePartition& part,
                   const PartitionLog& log, const std::atomic<bool>* cancel,
                   LccLidarCache* lidar_cache, LccProjectionDebug* projection, const LccProjectionMasks* masks);

LccMaskGeometry lcc_training_mask_geometry(const ParsedDataset& ds, const ScenePartition& part,
                                           const PartitionLog& log);
std::vector<std::string> write_lcc_training_masks(const ParsedDataset& ds, const LccMaskGeometry& geometry,
                                                 const SpatialPart& part, const Region& region,
                                                 double relative_scale, std::optional<double> sky_angle,
                                                 const std::string& dir, bool flip_existing, double* masked_share);

}  // namespace spirula
