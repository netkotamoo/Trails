#include "ui/menu.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "core/config.hpp"
#include "core/math_utils.hpp"
#include "core/tuning.hpp"
#include "input/input.hpp"
#include "render/hud.hpp"

namespace trails {
namespace {

using math::clamp;
using math::clamp01;

// ---------------------------------------------------------------------------
// The screens, as data. Every string here is drawn with the HUD's 5x7 font,
// whose character set is " A-Z 0-9 + - . : / ( ) " - there is no comma, no
// percent sign and no exclamation mark, so the wording avoids them.
// ---------------------------------------------------------------------------
constexpr const char* kMainItems[] = {"PLAYGROUND", "TIME TRIAL", "SETTINGS", "QUIT"};
constexpr int kMainCount = 4;

constexpr const char* kPauseItems[] = {"RESUME", "RESTART", "SETTINGS", "MAIN MENU",
                                       "QUIT"};
constexpr int kPauseCount = 5;

struct SettingRow {
  const char* label;
  bool editable;  // left/right change it; the last row is just a way out
};
constexpr SettingRow kSettingRows[] = {
    {"MASTER VOLUME", true}, {"EFFECTS VOLUME", true}, {"AMBIENT VOLUME", true},
    {"DIFFICULTY", true},    {"VSYNC", true},          {"BACK", false},
};
constexpr int kSettingCount = 6;

constexpr glm::vec4 kInkDim(0.02f, 0.03f, 0.05f, 0.62f);
constexpr glm::vec4 kInkPanel(0.05f, 0.06f, 0.10f, 0.80f);
constexpr glm::vec4 kInkWhite(1.0f, 1.0f, 1.0f, 1.0f);
constexpr glm::vec4 kInkGrey(0.76f, 0.80f, 0.87f, 0.86f);
constexpr glm::vec4 kInkAccent(0.96f, 0.79f, 0.33f, 1.0f);
constexpr glm::vec4 kInkBar(1.0f, 1.0f, 1.0f, 0.14f);

std::string integer(int value) { return std::to_string(value); }

/** Volumes show as n/10: the font has no percent sign. */
std::string tenths(float value) {
  return integer(static_cast<int>(std::lround(value * 10.0f))) + "/10";
}

std::string settingValueText(const UiState& ui, int row) {
  switch (row) {
    case 0:
      return tenths(ui.volumes[0]);
    case 1:
      return tenths(ui.volumes[1]);
    case 2:
      return tenths(ui.volumes[2]);
    case 3:
      return tuning::label(static_cast<tuning::Level>(ui.difficulty));
    case 4:
      return ui.vsync ? "ON" : "OFF";
    default:
      return std::string();
  }
}

float uiScale(int height) {
  return clamp(std::round(static_cast<float>(height) / 360.0f), 2.0f, 4.0f);
}

void centered(Hud& hud, float width, float y, float scale, const glm::vec4& color,
              const std::string& value, bool shadow) {
  hud.text((width - Hud::textWidth(scale, value)) * 0.5f, y, scale, color, value, shadow);
}

/** The whole-screen dimmer that sits behind every menu, over the live world. */
void drawBackdrop(Hud& hud, float width, float height) {
  hud.rect(0.0f, 0.0f, width, height, kInkDim);
}

}  // namespace

MenuAction handleMenuInput(UiState& ui, const MenuNav& nav) {
  switch (ui.screen) {
    case Screen::kMainMenu: {
      if (nav.up) ui.mainIndex = (ui.mainIndex + kMainCount - 1) % kMainCount;
      if (nav.down) ui.mainIndex = (ui.mainIndex + 1) % kMainCount;
      if (nav.back) return MenuAction::kQuit;
      if (!nav.confirm) return MenuAction::kNone;
      switch (ui.mainIndex) {
        case 0:
          ui.pendingMap = 1;  // the playground pad
          return MenuAction::kPlay;
        case 1:
          ui.pendingMap = 0;  // the sculpted time-trial hill
          return MenuAction::kPlay;
        case 2:
          ui.settingsReturn = Screen::kMainMenu;
          ui.settingsIndex = 0;
          ui.screen = Screen::kSettings;
          return MenuAction::kOpenSettings;
        default:
          return MenuAction::kQuit;
      }
    }

    case Screen::kPaused: {
      if (nav.up) ui.pauseIndex = (ui.pauseIndex + kPauseCount - 1) % kPauseCount;
      if (nav.down) ui.pauseIndex = (ui.pauseIndex + 1) % kPauseCount;
      if (nav.back) return MenuAction::kResume;
      if (!nav.confirm) return MenuAction::kNone;
      switch (ui.pauseIndex) {
        case 0:
          return MenuAction::kResume;
        case 1:
          return MenuAction::kRestart;
        case 2:
          ui.settingsReturn = Screen::kPaused;
          ui.settingsIndex = 0;
          ui.screen = Screen::kSettings;
          return MenuAction::kOpenSettings;
        case 3:
          return MenuAction::kMainMenu;
        default:
          return MenuAction::kQuit;
      }
    }

    case Screen::kSettings: {
      if (nav.up) ui.settingsIndex = (ui.settingsIndex + kSettingCount - 1) % kSettingCount;
      if (nav.down) ui.settingsIndex = (ui.settingsIndex + 1) % kSettingCount;
      if (nav.back) {
        ui.screen = ui.settingsReturn;
        return MenuAction::kLeaveSettings;
      }

      const int row = ui.settingsIndex;
      const bool editable = kSettingRows[row].editable;

      // Confirm on the BACK row (or on a row that is not editable) leaves.
      if (nav.confirm && !editable) {
        ui.screen = ui.settingsReturn;
        return MenuAction::kLeaveSettings;
      }

      int step = 0;
      if (nav.left) step -= 1;
      if (nav.right) step += 1;
      // Confirm on an editable row counts as "step forward", so a pad with only
      // one comfortable button can still work the screen.
      if (nav.confirm && editable && row != 0 && row != 1 && row != 2) step += 1;

      if (step == 0) return MenuAction::kNone;

      if (row < 3) {
        const float next = clamp01(ui.volumes[row] +
                                   static_cast<float>(step) * ui::kVolumeStep);
        if (next == ui.volumes[row]) return MenuAction::kNone;
        ui.volumes[row] = next;
        return MenuAction::kVolumesChanged;
      }
      if (row == 3) {
        const tuning::Level current = static_cast<tuning::Level>(ui.difficulty);
        const tuning::Level next = step > 0 ? tuning::next(current) : tuning::previous(current);
        ui.difficulty = static_cast<int>(next);
        return MenuAction::kDifficultyChanged;
      }
      if (row == 4) {
        ui.vsync = !ui.vsync;
        return MenuAction::kVsyncChanged;
      }
      return MenuAction::kNone;
    }

    default:
      return MenuAction::kNone;
  }
}

void drawMenu(Hud& hud, const UiState& ui, int width, int height) {
  hud.begin(width, height);

  const float w = static_cast<float>(width);
  const float h = static_cast<float>(height);
  const float scale = uiScale(height);
  const float unit = 6.0f * scale;
  const float titleScale = scale + 2.0f;
  const float itemScale = scale + 1.0f;
  const float hintScale = std::max(2.0f, scale - 1.0f);
  const float rowH = Hud::lineAdvance(itemScale);
  const float textH = Hud::glyphHeight(itemScale);

  drawBackdrop(hud, w, h);

  const char* title = "TRAILS";
  if (ui.screen == Screen::kPaused) title = "PAUSED";
  if (ui.screen == Screen::kSettings) title = "SETTINGS";
  centered(hud, w, h * 0.13f, titleScale, kInkWhite, title, true);

  if (ui.screen == Screen::kSettings) {
    // --- Settings: a label column and a value column ----------------------
    const float panelW = std::min(w * 0.74f, 46.0f * unit);
    const float panelX = (w - panelW) * 0.5f;
    const float y = h * 0.30f;

    hud.rect(panelX - unit, y - unit * 0.8f, panelW + unit * 2.0f,
             rowH * static_cast<float>(kSettingCount) + unit * 1.6f, kInkPanel);

    for (int i = 0; i < kSettingCount; ++i) {
      const float ry = y + rowH * static_cast<float>(i);
      const bool selected = i == ui.settingsIndex;
      if (selected) {
        hud.rect(panelX - unit * 0.5f, ry - unit * 0.30f, panelW + unit,
                 textH + unit * 0.6f, kInkBar);
        hud.rect(panelX - unit * 0.5f, ry - unit * 0.30f, unit * 0.22f,
                 textH + unit * 0.6f, kInkAccent);
      }
      hud.text(panelX, ry, itemScale, selected ? kInkWhite : kInkGrey,
               kSettingRows[i].label, false);

      const std::string value = settingValueText(ui, i);
      if (!value.empty()) {
        hud.text(panelX + panelW - Hud::textWidth(itemScale, value), ry, itemScale,
                 selected ? kInkAccent : kInkGrey, value, false);
      }
    }

    centered(hud, w, y + rowH * static_cast<float>(kSettingCount) + unit * 1.2f, hintScale,
             kInkGrey, "DIFFICULTY SETS HOW HARSH LANDINGS ARE", false);
    centered(hud, w, y + rowH * static_cast<float>(kSettingCount) + unit * 3.0f, hintScale,
             kInkGrey, ui.gamepad ? "STICK L/R ADJUST   B BACK"
                                  : "LEFT/RIGHT ADJUST   ESC BACK",
             false);
    hud.end();
    return;
  }

  // --- Main menu and pause menu: a list of choices ------------------------
  const char* const* items = ui.screen == Screen::kPaused ? kPauseItems : kMainItems;
  const int count = ui.screen == Screen::kPaused ? kPauseCount : kMainCount;
  const int selected = ui.screen == Screen::kPaused ? ui.pauseIndex : ui.mainIndex;

  float maxWidth = 0.0f;
  for (int i = 0; i < count; ++i) {
    maxWidth = std::max(maxWidth, Hud::textWidth(itemScale, items[i]));
  }
  const float boxW = maxWidth + unit * 2.0f;
  const float boxX = (w - boxW) * 0.5f;
  const float y = h * 0.32f;

  hud.rect(boxX - unit, y - unit * 0.8f, boxW + unit * 2.0f,
           rowH * static_cast<float>(count) + unit * 1.6f, kInkPanel);

  for (int i = 0; i < count; ++i) {
    const float ry = y + rowH * static_cast<float>(i);
    const bool isSelected = i == selected;
    if (isSelected) {
      hud.rect(boxX - unit * 0.5f, ry - unit * 0.30f, boxW + unit, textH + unit * 0.6f,
               kInkBar);
      hud.rect(boxX - unit * 0.5f, ry - unit * 0.30f, unit * 0.22f, textH + unit * 0.6f,
               kInkAccent);
    }
    hud.text(boxX, ry, itemScale, isSelected ? kInkWhite : kInkGrey, items[i], false);
  }

  centered(hud, w, y + rowH * static_cast<float>(count) + unit * 1.6f, hintScale, kInkGrey,
           ui.gamepad ? "D-PAD CHOOSE   A SELECT   B BACK"
                      : "UP/DOWN CHOOSE   ENTER SELECT   ESC BACK",
           false);

  hud.end();
}

void drawLoading(Hud& hud, const UiState& ui, int width, int height) {
  hud.begin(width, height);

  const float w = static_cast<float>(width);
  const float h = static_cast<float>(height);
  const float scale = uiScale(height);
  const float titleScale = scale + 2.0f;
  const float nameScale = scale + 1.0f;
  const float tipScale = std::max(2.0f, scale - 1.0f);

  hud.rect(0.0f, 0.0f, w, h, glm::vec4(0.02f, 0.03f, 0.05f, 0.90f));

  centered(hud, w, h * 0.40f, titleScale, kInkWhite, "LOADING", false);
  centered(hud, w, h * 0.40f + Hud::lineAdvance(titleScale) * 1.5f, nameScale, kInkAccent,
           ui.mapName, false);

  const float barW = w * 0.34f;
  const float barH = 3.0f * scale;
  const float barX = (w - barW) * 0.5f;
  const float barY = h * 0.56f;
  const float progress =
      clamp01(1.0f - ui.loadingTimer / std::max(ui.loadingTotal, 1e-3f));
  hud.rect(barX, barY, barW, barH, glm::vec4(1.0f, 1.0f, 1.0f, 0.16f));
  hud.rect(barX, barY, barW * progress, barH, kInkAccent);

  centered(hud, w, h * 0.66f, tipScale, kInkGrey,
           ui.gamepad ? "R STICK SPIN   LB TUCK   A HOP"
                      : "ARROWS FLY   Q/E SPIN   SPACE HOP",
           false);

  hud.end();
}

}  // namespace trails
