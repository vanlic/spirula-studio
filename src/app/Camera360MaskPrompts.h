#pragma once

namespace app {

inline constexpr char kCamera360MaskPrompt[] =
    "tourist; visitor; pedestrian; photographer; child; person; hand; backpack; "
    "selfie stick; shadow of person";
inline constexpr char kCamera360NegativeMaskPrompt[] = "painting; statue; poster";
inline constexpr char kCamera360FeatureMaskPrompt[] = "sky; cloud; water; wave";

}  // namespace app
