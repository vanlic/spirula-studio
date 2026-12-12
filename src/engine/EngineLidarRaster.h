#pragma once

#include "engine/EngineState.h"
#include "kernels/raster/LidarRaster.cuh"
#include "shaders/screen_layout.h"

inline LidarRasterParams lidar_raster_params(const ForwardCache& f) {
    LidarRasterParams p{};
    p.pixels = f.lidar_pixels.data_ptr();
    p.count = int(f.lidar_pixels.size());
    p.offsets = f.tile_offsets.data_ptr();
    p.ids = f.flatten_ids.data_ptr();
    p.intersections = int(f.flatten_ids.size());
    p.screen = f.splats_s[0].data_ptr();
    p.depth = std::get<1>(f.renders).data_ptr();
    p.transmittance = f.render_Ts.data_ptr();
    p.last = f.last_ids.data_ptr();
    return p;
}
