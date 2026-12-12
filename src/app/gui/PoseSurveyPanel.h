#pragma once

#ifdef SS_TOOL_SFM
#include "app/PoseSurvey.h"
#include "app/gui/CommandRunner.h"
#include "app/gui/FileDialog.h"
#include "i18n/Message.h"

#include <functional>

namespace gui {

class PoseSurveyPanel {
public:
    void drawButton(const std::string& workspace, bool disabled);
    void drawCaptureButton(bool disabled, bool full_width = false);
    void draw(bool disabled, const std::function<void(const std::string&)>& open_model);
    bool busy() const { return runner_.busy(); }

private:
    struct Table {
        app::survey::PoseTable input;
        std::vector<std::string> columns;
        std::string error;
        void preview();
    };
    bool pathRow(const spirula::i18n::Msg& label, std::string& path, FileDialog::Mode mode,
                 const std::vector<std::string>& extensions = {}, bool relative = false);
    void start();
    void drawCapture();
    void drawSurvey();

    bool open_ = false, plane_ = false, replace_ = false;
    bool capture_ = false;
    int capture_method_ = 0;
    int capture_mask_ = 0;
    int capture_progressive_ = 0;
    std::string capture_root_, capture_config_, capture_model_;
    float focal_ = 0, overlap_ = 80;
    std::string images_, output_, masks_, scan_, transform_, intrinsics_, flat_;
    std::string first_ = "0", second_ = "1", status_;
    std::vector<Table> tables_{1};
    std::vector<std::string> log_;
    FileDialog picker_;
    std::string* pick_target_ = nullptr;
    bool relative_pick_ = false;
    CommandRunner runner_;
};

}  // namespace gui
#endif
