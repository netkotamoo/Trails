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

constexpr glm::vec4 kInkDim(0.012f, 0.020f, 0.028f, 0.78f);
constexpr glm::vec4 kInkPanel(0.035f, 0.052f, 0.060f, 0.94f);
constexpr glm::vec4 kInkWhite(1.0f, 1.0f, 1.0f, 1.0f);
constexpr glm::vec4 kInkGrey(0.70f, 0.77f, 0.78f, 0.92f);
constexpr glm::vec4 kInkAccent(1.0f, 0.66f, 0.035f, 1.0f);
constexpr glm::vec4 kInkBar(0.12f, 0.17f, 0.18f, 0.96f);
constexpr glm::vec4 kInkMuted(0.30f, 0.37f, 0.38f, 0.75f);
constexpr glm::vec4 kInkGoldDim(0.72f, 0.42f, 0.04f, 0.45f);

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

void centeredIn(Hud& hud, float x, float width, float y, float scale,
                const glm::vec4& color, const std::string& value, bool shadow) {
  hud.text(x + (width - Hud::textWidth(scale, value)) * 0.5f, y, scale, color, value,
           shadow);
}

void angularPanel(Hud& hud, float x, float y, float width, float height,
                  const glm::vec4& color, float cut) {
  cut = std::min(cut, width * 0.2f);
  hud.rect(x + cut, y, width - cut * 2.0f, height, color);
  hud.triangle(x + cut, y, x + cut, y + height, x, y + height * 0.5f, color);
  hud.triangle(x + width - cut, y, x + width, y + height * 0.5f,
               x + width - cut, y + height, color);
}

void drawBrandMark(Hud& hud, float x, float y, float width, float height) {
  const float base = y + height;
  hud.circle(x + width * 0.77f, y + height * 0.22f, height * 0.16f, kInkAccent);
  hud.triangle(x, base, x + width * 0.38f, y + height * 0.14f,
               x + width * 0.75f, base, kInkWhite);
  hud.triangle(x + width * 0.35f, base, x + width * 0.62f, y + height * 0.40f,
               x + width * 0.96f, base, kInkGrey);
  hud.triangle(x + width * 0.25f, base - height * 0.21f,
               x + width * 0.39f, y + height * 0.52f,
               x + width * 0.53f, base - height * 0.21f, kInkPanel);
}

void drawMountainIcon(Hud& hud, float x, float y, float width, float height,
                     const glm::vec4& color) {
  hud.triangle(x, y + height, x + width * 0.38f, y + height * 0.12f,
               x + width * 0.76f, y + height, color);
  hud.triangle(x + width * 0.45f, y + height, x + width * 0.70f, y + height * 0.40f,
               x + width, y + height, kInkGrey);
  hud.triangle(x + width * 0.26f, y + height * 0.57f,
               x + width * 0.38f, y + height * 0.31f,
               x + width * 0.50f, y + height * 0.57f, kInkPanel);
}

void drawSectionLabel(Hud& hud, float x, float y, float scale, const char* label) {
  hud.rect(x, y + scale * 2.5f, scale * 5.0f, scale, kInkAccent);
  hud.text(x + scale * 8.0f, y, scale, kInkAccent, label, false);
}

void drawArrow(Hud& hud, float x, float y, float size, const glm::vec4& color) {
  hud.triangle(x, y, x + size, y + size * 0.5f, x, y + size, color);
}

/** The whole-screen dimmer that sits behind every menu, over the live world. */
void drawBackdrop(Hud& hud, float width, float height) {
  hud.rect(0.0f, 0.0f, width, height, kInkDim);
  hud.rect(0.0f, 0.0f, width, std::max(2.0f, height * 0.004f), kInkAccent);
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
          ui.pendingMap = 0;  // slopestyle free ride
          return MenuAction::kPlay;
        case 1:
          ui.pendingMap = 1;  // timed downhill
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
  const float textScale = scale + 1.0f;
  const float hintScale = std::max(2.0f, scale - 1.0f);
  drawBackdrop(hud, w, h);

  if (ui.screen == Screen::kMainMenu) {
    const float logoX = w * 0.075f;
    const float logoY = h * 0.085f;
    drawBrandMark(hud, logoX, logoY, w * 0.13f, h * 0.10f);
    hud.text(w * 0.225f, h * 0.105f, scale + 4.0f, kInkWhite, "TRAILS", true);
    hud.text(w * 0.229f, h * 0.205f, scale, kInkGrey, "RIDE EXPLORE IMPROVE", false);
    hud.text(w * 0.78f, h * 0.14f, hintScale, kInkGrey, "DOWNHILL MTB", false);
    hud.rect(w * 0.075f, h * 0.285f, w * 0.85f, 1.5f, kInkMuted);
    hud.rect(w * 0.075f, h * 0.285f, w * 0.16f, 2.5f, kInkAccent);

    const float menuX = w * 0.075f;
    const float menuY = h * 0.345f;
    const float menuW = w * 0.405f;
    const float buttonH = h * 0.078f;
    const float gap = h * 0.016f;
    drawSectionLabel(hud, menuX, menuY - h * 0.055f, hintScale, "CHOOSE YOUR RIDE");

    for (int i = 0; i < kMainCount; ++i) {
      const float y = menuY + static_cast<float>(i) * (buttonH + gap);
      const bool selected = i == ui.mainIndex;
      const glm::vec4 fill = selected ? kInkAccent : kInkPanel;
      angularPanel(hud, menuX, y, menuW, buttonH, fill, buttonH * 0.20f);
      if (!selected) {
        hud.rect(menuX + buttonH * 0.34f, y + buttonH - 2.0f,
                 menuW - buttonH * 0.68f, 1.0f, kInkMuted);
      }
      const std::string number = (i < 9 ? "0" : "") + integer(i + 1);
      const glm::vec4 labelColor = selected ? kInkPanel : kInkWhite;
      hud.text(menuX + w * 0.026f, y + (buttonH - Hud::glyphHeight(textScale)) * 0.5f,
               hintScale, selected ? kInkPanel : kInkAccent, number, false);
      hud.text(menuX + w * 0.075f, y + (buttonH - Hud::glyphHeight(textScale)) * 0.5f,
               textScale, labelColor, kMainItems[i], false);
      drawArrow(hud, menuX + menuW - w * 0.045f, y + buttonH * 0.34f,
                buttonH * 0.30f, labelColor);
    }

    const float cardX = w * 0.535f;
    const float cardY = h * 0.345f;
    const float cardW = w * 0.39f;
    const float cardH = h * 0.405f;
    angularPanel(hud, cardX, cardY, cardW, cardH, kInkPanel, h * 0.025f);
    drawSectionLabel(hud, cardX + w * 0.035f, cardY + h * 0.035f, hintScale,
                     ui.mainIndex < 2 ? "TRAIL SELECT" : "RIDE CONTROL");
    drawMountainIcon(hud, cardX + cardW * 0.34f, cardY + cardH * 0.19f,
                     cardW * 0.34f, cardH * 0.24f,
                     ui.mainIndex == 0 ? kInkAccent : kInkWhite);

    const char* detailTitle = "PLAYGROUND";
    const char* detailA = "OPEN PARK SESSION";
    const char* detailB = "PRACTICE TRICKS AND";
    const char* detailC = "EXPLORE THE FEATURES";
    if (ui.mainIndex == 1) {
      detailTitle = "TIME TRIAL";
      detailA = "DOWNHILL RACE";
      detailB = "CHASE THE CLOCK";
      detailC = "FIND A CLEAN LINE";
    } else if (ui.mainIndex == 2) {
      detailTitle = "RIDE SETTINGS";
      detailA = "AUDIO AND GAMEPLAY";
      detailB = "TUNE THE RIDE TO";
      detailC = "YOUR PREFERENCE";
    } else if (ui.mainIndex == 3) {
      detailTitle = "QUIT TRAILS";
      detailA = "END THIS SESSION";
      detailB = "YOUR NEXT RUN";
      detailC = "IS JUST A RIDE AWAY";
    }
    centeredIn(hud, cardX, cardW, cardY + cardH * 0.56f, scale + 2.0f,
               kInkWhite, detailTitle, false);
    centeredIn(hud, cardX, cardW, cardY + cardH * 0.72f, hintScale,
               kInkAccent, detailA, false);
    centeredIn(hud, cardX, cardW, cardY + cardH * 0.82f, hintScale,
               kInkGrey, detailB, false);
    centeredIn(hud, cardX, cardW, cardY + cardH * 0.91f, hintScale,
               kInkGrey, detailC, false);

    centered(hud, w, h * 0.91f, hintScale, kInkGrey,
             ui.gamepad ? "D-PAD CHOOSE   A SELECT   B BACK"
                        : "UP DOWN CHOOSE   ENTER SELECT   ESC BACK",
             false);
  } else if (ui.screen == Screen::kSettings) {
    const float panelX = w * 0.14f;
    const float panelY = h * 0.205f;
    const float panelW = w * 0.72f;
    const float panelH = h * 0.66f;
    angularPanel(hud, panelX, panelY, panelW, panelH, kInkPanel, h * 0.025f);
    drawBrandMark(hud, panelX + w * 0.04f, panelY + h * 0.045f,
                  w * 0.075f, h * 0.065f);
    hud.text(panelX + w * 0.14f, panelY + h * 0.045f, scale + 3.0f,
             kInkWhite, "SETTINGS", false);
    hud.text(panelX + w * 0.14f, panelY + h * 0.125f, hintScale,
             kInkGrey, "TUNE YOUR RIDE", false);
    hud.rect(panelX + w * 0.04f, panelY + h * 0.205f,
             panelW - w * 0.08f, 1.5f, kInkMuted);

    const float rowH = h * 0.073f;
    const float rowStart = panelY + h * 0.235f;
    for (int i = 0; i < kSettingCount; ++i) {
      const float y = rowStart + static_cast<float>(i) * rowH;
      const bool selected = i == ui.settingsIndex;
      if (selected) {
        angularPanel(hud, panelX + w * 0.035f, y, panelW - w * 0.07f,
                     rowH * 0.82f, kInkBar, rowH * 0.18f);
        hud.rect(panelX + w * 0.055f, y + rowH * 0.15f,
                 w * 0.003f, rowH * 0.52f, kInkAccent);
      }
      const float labelY = y + (rowH * 0.82f - Hud::glyphHeight(textScale)) * 0.5f;
      hud.text(panelX + w * 0.075f, labelY, textScale,
               selected ? kInkWhite : kInkGrey, kSettingRows[i].label, false);

      if (i < 3) {
        const float barX = panelX + panelW * 0.62f;
        const float barW = w * 0.010f;
        const float barGap = w * 0.0045f;
        const float barH = rowH * 0.42f;
        const float barY = y + rowH * 0.20f;
        const int active = static_cast<int>(std::lround(ui.volumes[i] * 10.0f));
        for (int bar = 0; bar < 10; ++bar) {
          hud.rect(barX + static_cast<float>(bar) * (barW + barGap), barY, barW, barH,
                   bar < active ? (selected ? kInkAccent : kInkGrey) : kInkMuted);
        }
        const std::string value = tenths(ui.volumes[i]);
        hud.text(panelX + panelW - w * 0.07f - Hud::textWidth(hintScale, value),
                 labelY + (Hud::glyphHeight(textScale) - Hud::glyphHeight(hintScale)) * 0.5f,
                 hintScale, selected ? kInkAccent : kInkGrey, value, false);
      } else {
        const std::string value = settingValueText(ui, i);
        if (!value.empty()) {
          hud.text(panelX + panelW - w * 0.075f - Hud::textWidth(textScale, value),
                   labelY, textScale, selected ? kInkAccent : kInkGrey, value, false);
        }
      }
    }
    centered(hud, w, h * 0.91f, hintScale, kInkGrey,
             ui.gamepad ? "STICK L R ADJUST   B BACK"
                        : "LEFT RIGHT ADJUST   ESC BACK",
             false);
  } else {
    const bool paused = ui.screen == Screen::kPaused;
    const char* const* items = paused ? kPauseItems : kMainItems;
    const int count = paused ? kPauseCount : kMainCount;
    const int selected = paused ? ui.pauseIndex : ui.mainIndex;
    drawBrandMark(hud, w * 0.11f, h * 0.105f, w * 0.075f, h * 0.075f);
    hud.text(w * 0.205f, h * 0.12f, scale + 2.0f, kInkWhite, "TRAILS", false);
    hud.text(w * 0.72f, h * 0.14f, hintScale, kInkAccent,
             paused ? "RIDE PAUSED" : "MENU", false);

    const float panelX = w * 0.12f;
    const float panelY = h * 0.27f;
    const float panelW = w * 0.76f;
    const float panelH = h * 0.55f;
    angularPanel(hud, panelX, panelY, panelW, panelH, kInkPanel, h * 0.025f);
    drawSectionLabel(hud, panelX + w * 0.055f, panelY + h * 0.045f,
                     hintScale, paused ? "SESSION" : "NAVIGATION");
    const float rowH = h * 0.078f;
    const float rowStart = panelY + h * 0.13f;
    for (int i = 0; i < count; ++i) {
      const float y = rowStart + static_cast<float>(i) * rowH;
      const bool isSelected = i == selected;
      if (isSelected) {
        angularPanel(hud, panelX + w * 0.04f, y, w * 0.38f, rowH * 0.78f,
                     kInkBar, rowH * 0.15f);
        hud.rect(panelX + w * 0.055f, y + rowH * 0.14f,
                 w * 0.003f, rowH * 0.50f, kInkAccent);
      }
      hud.text(panelX + w * 0.085f,
               y + (rowH * 0.78f - Hud::glyphHeight(textScale)) * 0.5f,
               textScale, isSelected ? kInkWhite : kInkGrey, items[i], false);
      if (isSelected) {
        drawArrow(hud, panelX + w * 0.37f, y + rowH * 0.28f,
                  rowH * 0.23f, kInkAccent);
      }
    }
    hud.rect(panelX + panelW * 0.51f, panelY + h * 0.11f, 1.5f,
             panelH - h * 0.22f, kInkMuted);
    drawMountainIcon(hud, panelX + panelW * 0.64f, panelY + h * 0.13f,
                     panelW * 0.20f, panelH * 0.22f, kInkAccent);
    const float infoX = panelX + panelW * 0.55f;
    const float infoW = panelW * 0.42f;
    centeredIn(hud, infoX, infoW, panelY + panelH * 0.52f, scale + 1.0f,
               kInkWhite, paused ? "TAKE A BREATHER" : "READY TO RIDE", false);
    centeredIn(hud, infoX, infoW, panelY + panelH * 0.65f, hintScale,
               kInkGrey, paused ? "YOUR RUN IS ON HOLD" : "PICK A TRAIL", false);
    centeredIn(hud, infoX, infoW, panelY + panelH * 0.75f, hintScale,
               kInkGrey, "RIDE EXPLORE IMPROVE", false);
    centered(hud, w, h * 0.91f, hintScale, kInkGrey,
             ui.gamepad ? "D-PAD CHOOSE   A SELECT   B BACK"
                        : "UP DOWN CHOOSE   ENTER SELECT   ESC BACK",
             false);
  }

  hud.end();
}

void drawLoading(Hud& hud, const UiState& ui, int width, int height) {
  hud.begin(width, height);

  const float w = static_cast<float>(width);
  const float h = static_cast<float>(height);
  const float scale = uiScale(height);
  const float tipScale = std::max(2.0f, scale - 1.0f);
  hud.rect(0.0f, 0.0f, w, h, kInkDim);
  hud.rect(0.0f, 0.0f, w, std::max(2.0f, h * 0.004f), kInkAccent);

  const float panelW = w * 0.58f;
  const float panelH = h * 0.48f;
  const float panelX = (w - panelW) * 0.5f;
  const float panelY = h * 0.25f;
  angularPanel(hud, panelX, panelY, panelW, panelH, kInkPanel, h * 0.035f);
  drawBrandMark(hud, w * 0.43f, h * 0.29f, w * 0.14f, h * 0.12f);
  centered(hud, w, h * 0.44f, scale + 2.0f, kInkWhite, "LOADING", false);
  centered(hud, w, h * 0.54f, scale + 1.0f, kInkAccent, ui.mapName, false);

  const float barW = w * 0.38f;
  const float barH = 4.0f * scale;
  const float barX = (w - barW) * 0.5f;
  const float barY = h * 0.64f;
  const float progress =
      clamp01(1.0f - ui.loadingTimer / std::max(ui.loadingTotal, 1e-3f));
  angularPanel(hud, barX, barY, barW, barH, kInkMuted, barH * 0.7f);
  if (progress > 0.0f) {
    angularPanel(hud, barX, barY, barW * progress, barH, kInkAccent,
                 std::min(barH * 0.7f, barW * progress * 0.2f));
  }

  centered(hud, w, h * 0.82f, tipScale, kInkGrey,
           ui.gamepad ? "R STICK SPIN   LB TUCK   A HOP"
                      : "ARROWS FLY   Q/E SPIN   SPACE HOP",
           false);

  hud.end();
}

}  // namespace trails
