#include "ui/menu.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "bike/rider_blob.hpp"
#include "core/config.hpp"
#include "core/math_utils.hpp"
#include "core/tuning.hpp"
#include "input/input.hpp"
#include "render/hud.hpp"
#include "render/renderer.hpp"

namespace trails {
namespace {

using math::clamp;
using math::clamp01;

// ---------------------------------------------------------------------------
// The screens, as data. Every string here is drawn with the HUD's 5x7 font,
// whose character set is " A-Z 0-9 + - . : / ( ) " - there is no comma, no
// percent sign and no exclamation mark, so the wording avoids them.
// ---------------------------------------------------------------------------
constexpr const char* kMainItems[] = {"PLAYGROUND", "TIME TRIAL", "ALPINE PARK",
                                      "SETTINGS", "QUIT"};
constexpr int kMainCount = 5;

constexpr const char* kPauseItems[] = {"RESUME", "RESTART", "SETTINGS", "MAIN MENU",
                                       "QUIT"};
constexpr int kPauseCount = 5;

struct SettingRow {
  const char* label;
  bool editable;  // left/right change it; the last row is just a way out
};
constexpr SettingRow kSettingRows[] = {
    {"MASTER VOLUME", true}, {"EFFECTS VOLUME", true}, {"AMBIENT VOLUME", true},
    {"DIFFICULTY", true},    {"GRAPHICS", true},       {"VSYNC", true},
    {"RIDER", true},         {"BACK", false},
};
constexpr int kSettingCount = 8;
constexpr int kGraphicsRow = 4;
constexpr int kVsyncRow = 5;
constexpr int kRiderRow = 6;

// The five baked outfits (assets/rider_0*.rdr), named after the models they came
// from. Spelled out here rather than in the baked files: the blob is geometry,
// and the menu is the only thing that needs a human-readable label. The font has
// no comma or percent, so the names stay plain.
constexpr const char* kRiderNames[riderblob::kOutfitCount] = {
    "TRAILS", "STUNTZ", "ENDURO", "SENDIT", "FREERIDE"};

std::string riderName(int outfit) {
  const int count = riderblob::kOutfitCount;
  const int index = ((outfit % count) + count) % count;
  return kRiderNames[index];
}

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
    case kGraphicsRow:
      return graphicsPresetLabel(static_cast<GraphicsPreset>(ui.graphicsPreset));
    case kVsyncRow:
      return ui.vsync ? "ON" : "OFF";
    case kRiderRow:
      return riderName(ui.riderOutfit);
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
  if (hud.hasLogo()) {
    const float size = std::min(width, height);
    const float lx = x + (width - size) * 0.5f;
    const float ly = y + (height - size) * 0.5f;
    const float border = std::max(1.5f, size * 0.045f);
    hud.rect(lx - border, ly - border, size + border * 2.0f, size + border * 2.0f, kInkAccent);
    hud.logo(lx, ly, size, size, 1.0f);
    return;
  }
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

/** Framed showcase card for the TRAILS canyon jump artwork on Main Menu & Loading. */
void drawLogoShowcase(Hud& hud, float cx, float cy, float size) {
  if (!hud.hasLogo()) {
    drawBrandMark(hud, cx - size * 0.5f, cy - size * 0.5f, size, size);
    return;
  }
  const float x = cx - size * 0.5f;
  const float y = cy - size * 0.5f;
  const float frame = std::max(3.0f, size * 0.032f);
  const float accent = std::max(2.0f, size * 0.014f);
  hud.rect(x - frame - accent, y - frame - accent,
           size + (frame + accent) * 2.0f, size + (frame + accent) * 2.0f, kInkGoldDim);
  hud.rect(x - frame, y - frame, size + frame * 2.0f, size + frame * 2.0f, kInkPanel);
  hud.logo(x, y, size, size, 1.0f);
  // Crisp gold corner brackets so the photo integrates into the analog-gauge HUD motif.
  const float corner = size * 0.12f;
  hud.rect(x - frame, y - frame, corner, accent, kInkAccent);
  hud.rect(x - frame, y - frame, accent, corner, kInkAccent);
  hud.rect(x + size + frame - corner, y - frame, corner, accent, kInkAccent);
  hud.rect(x + size + frame - accent, y - frame, accent, corner, kInkAccent);
  hud.rect(x - frame, y + size + frame - accent, corner, accent, kInkAccent);
  hud.rect(x - frame, y + size + frame - corner, accent, corner, kInkAccent);
  hud.rect(x + size + frame - corner, y + size + frame - accent, corner, accent, kInkAccent);
  hud.rect(x + size + frame - accent, y + size + frame - corner, accent, corner, kInkAccent);
}

void drawSectionLabel(Hud& hud, float x, float y, float scale, const char* label) {
  hud.rect(x, y + scale * 2.5f, scale * 5.0f, scale, kInkAccent);
  hud.text(x + scale * 8.0f, y, scale, kInkAccent, label, false);
}

/**
 * The menu's motif, and the same instrument the HUD carries: a black analog
 * dial. Ticks sweep from low-left to low-right over the top, a red needle
 * points to `needle` in [0, 1] across that arc, and a bright hub caps the
 * spindle. Callers draw whatever they like inside it.
 */
void drawDial(Hud& hud, float cx, float cy, float radius, float needle) {
  constexpr float kPi = 3.14159265358979323846f;
  const float startAngle = -kPi * (2.0f / 3.0f);  // -120 deg: low left
  const float endAngle = kPi * (2.0f / 3.0f);     // +120 deg: low right
  const glm::vec2 centre(cx, cy);

  // A dark disc inside a lighter rim, exactly as on the HUD speedometer.
  hud.circle(cx, cy, radius, glm::vec4(0.070f, 0.082f, 0.090f, 0.85f));
  hud.circle(cx, cy, radius * 0.94f, glm::vec4(0.020f, 0.026f, 0.032f, 0.95f));

  constexpr int kTicks = 12;
  for (int i = 0; i <= kTicks; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(kTicks);
    const float angle = startAngle + t * (endAngle - startAngle);
    const glm::vec2 dir(std::sin(angle), -std::cos(angle));
    const glm::vec2 perp(-dir.y, dir.x);
    const bool major = (i % 3) == 0;
    const float inner = radius * (major ? 0.66f : 0.74f);
    const glm::vec2 tip = centre + dir * (radius * 0.88f);
    const glm::vec2 a = centre + dir * inner + perp * (radius * (major ? 0.028f : 0.014f));
    const glm::vec2 b = centre + dir * inner - perp * (radius * (major ? 0.028f : 0.014f));
    const glm::vec4 color = major ? glm::vec4(0.94f, 0.95f, 0.96f, 0.92f)
                                  : glm::vec4(0.55f, 0.60f, 0.63f, 0.70f);
    hud.triangle(tip.x, tip.y, a.x, a.y, b.x, b.y, color);
  }

  const float frac = clamp01(needle);
  const float needleAngle = startAngle + frac * (endAngle - startAngle);
  const glm::vec2 ndir(std::sin(needleAngle), -std::cos(needleAngle));
  const glm::vec2 nperp(-ndir.y, ndir.x);
  const glm::vec2 tip = centre + ndir * (radius * 0.80f);
  const glm::vec2 baseA = centre - ndir * (radius * 0.10f) + nperp * (radius * 0.055f);
  const glm::vec2 baseB = centre - ndir * (radius * 0.10f) - nperp * (radius * 0.055f);
  hud.triangle(tip.x, tip.y, baseA.x, baseA.y, baseB.x, baseB.y,
               glm::vec4(0.95f, 0.16f, 0.13f, 1.0f));
  hud.circle(cx, cy, radius * 0.075f, glm::vec4(0.90f, 0.91f, 0.94f, 1.0f));
  hud.circle(cx, cy, radius * 0.040f, glm::vec4(0.10f, 0.11f, 0.13f, 1.0f));
}

/** What a dial menu needs to draw itself: the items, the highlight and the
 *  captions around the dial. */
struct DialMenu {
  const char* const* items;
  int count;
  int selected;
  const char* heading;  // section label over the list
  const char* tag;      // small accent tag, top right
  const char* noteA;    // first caption line under the dial (may be empty)
  const char* noteB;    // second caption line (may be empty)
  bool showShowcase = false;  // Main Menu features the full framed TRAILS artwork card
};

/**
 * The redesigned menu: the list on the left as plain rows, an optional framed
 * hero logo card in the middle on the main screen, and a large analog dial on
 * the right whose needle sweeps with the highlight and whose hub carries the
 * item's number.
 */
void drawDialMenu(Hud& hud, float w, float h, float scale, bool gamepad,
                  const DialMenu& menu) {
  const float textScale = scale + 1.0f;
  const float hintScale = std::max(2.0f, scale - 1.0f);

  // Brand line across the top, with the app icon badge beside TRAILS.
  const float badgeSize = h * 0.082f;
  drawBrandMark(hud, w * 0.06f, h * 0.048f, badgeSize, badgeSize);
  hud.text(w * 0.06f + badgeSize + w * 0.016f, h * 0.078f, textScale, kInkWhite, "TRAILS", false);
  hud.text(w - w * 0.06f - Hud::textWidth(hintScale, menu.tag), h * 0.095f, hintScale,
           kInkAccent, menu.tag, false);
  hud.rect(w * 0.06f, h * 0.175f, w * 0.88f, 1.5f, kInkMuted);
  hud.rect(w * 0.06f, h * 0.175f, w * 0.13f, 2.5f, kInkAccent);
  drawSectionLabel(hud, w * 0.06f, h * 0.215f, hintScale, menu.heading);

  // Left: the list. Plain rows; the highlight is a quiet bar, not a filled panel.
  const float listX = menu.showShowcase ? w * 0.08f : w * 0.10f;
  const float listW = menu.showShowcase ? w * 0.27f : w * 0.30f;
  const float listY = h * 0.35f;
  const float rowH = h * 0.092f;
  for (int i = 0; i < menu.count; ++i) {
    const float y = listY + static_cast<float>(i) * rowH;
    const bool sel = i == menu.selected;
    if (sel) {
      hud.rect(listX - w * 0.018f, y - h * 0.012f, listW, rowH * 0.82f,
               glm::vec4(0.10f, 0.15f, 0.16f, 0.82f));
      hud.rect(listX - w * 0.018f, y - h * 0.012f, w * 0.0032f, rowH * 0.82f, kInkAccent);
    }
    hud.text(listX, y, textScale, sel ? kInkWhite : kInkGrey, menu.items[i], false);
  }

  // Centre (Main Menu): framed TRAILS canyon-jump hero photo card.
  if (menu.showShowcase) {
    const float heroSize = std::min(w * 0.22f, h * 0.38f);
    drawLogoShowcase(hud, w * 0.515f, h * 0.54f, heroSize);
  }

  // Right: the dial. The needle sweeps with the selection, the hub carries the
  // item's number - a car-dashboard read on the HUD's own instrument.
  const float radius = std::min(w, h) * (menu.showShowcase ? 0.142f : 0.155f);
  const float cx = menu.showShowcase ? w * 0.785f : w * 0.70f;
  const float cy = h * 0.46f;
  const float needle = menu.count > 1
                           ? static_cast<float>(menu.selected) /
                                 static_cast<float>(menu.count - 1)
                           : 0.0f;
  drawDial(hud, cx, cy, radius, needle);

  const std::string number =
      (menu.selected < 9 ? "0" : "") + integer(menu.selected + 1);
  const float hubScale = scale * 2.0f;
  hud.text(cx - Hud::textWidth(hubScale, number) * 0.5f,
           cy - Hud::glyphHeight(hubScale) * 0.5f, hubScale, kInkWhite, number, false);

  const float colX = cx - radius * 1.15f;
  const float colW = radius * 2.30f;
  float captionY = cy + radius * 1.10f;
  centeredIn(hud, colX, colW, captionY, textScale, kInkAccent, menu.items[menu.selected],
             false);
  captionY += Hud::lineAdvance(textScale);
  if (menu.noteA != nullptr && menu.noteA[0] != '\0') {
    centeredIn(hud, colX, colW, captionY, hintScale, kInkGrey, menu.noteA, false);
    captionY += Hud::lineAdvance(hintScale);
  }
  if (menu.noteB != nullptr && menu.noteB[0] != '\0') {
    centeredIn(hud, colX, colW, captionY, hintScale, kInkMuted, menu.noteB, false);
  }

  centered(hud, w, h * 0.91f, hintScale, kInkGrey,
           gamepad ? "D-PAD CHOOSE   A SELECT   B BACK"
                   : "UP DOWN CHOOSE   ENTER SELECT   ESC BACK",
           false);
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
          ui.pendingMap = 2;  // the alpine park descent
          return MenuAction::kPlay;
        case 3:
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
      if (row == kGraphicsRow) {
        const int count = static_cast<int>(GraphicsPreset::kCount);
        const int next = ((ui.graphicsPreset + step) % count + count) % count;
        if (next == ui.graphicsPreset) return MenuAction::kNone;
        ui.graphicsPreset = next;
        return MenuAction::kGraphicsChanged;
      }
      if (row == kVsyncRow) {
        ui.vsync = !ui.vsync;
        return MenuAction::kVsyncChanged;
      }
      if (row == kRiderRow) {
        const int count = riderblob::kOutfitCount;
        const int next = ((ui.riderOutfit + step) % count + count) % count;
        if (next == ui.riderOutfit) return MenuAction::kNone;
        ui.riderOutfit = next;
        return MenuAction::kRiderChanged;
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
    // The list, the dial, and a two-line note about whatever is highlighted.
    const char* noteA = "OPEN PARK SESSION";
    const char* noteB = "PRACTICE AND EXPLORE";
    if (ui.mainIndex == 1) {
      noteA = "DOWNHILL RACE";
      noteB = "CHASE THE CLOCK";
    } else if (ui.mainIndex == 2) {
      noteA = "A LONG MOUNTAIN RUN";
      noteB = "SUMMIT TO VALLEY";
    } else if (ui.mainIndex == 3) {
      noteA = "AUDIO AND GAMEPLAY";
      noteB = "TUNE THE RIDE";
    } else if (ui.mainIndex == 4) {
      noteA = "END THIS SESSION";
      noteB = "RIDE AGAIN SOON";
    }
    const DialMenu menu{kMainItems,    kMainCount, ui.mainIndex, "CHOOSE YOUR RIDE",
                        "DOWNHILL MTB", noteA,      noteB,        true};
    drawDialMenu(hud, w, h, scale, ui.gamepad, menu);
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
    // The motif carried through: a small dial reads the highlighted setting.
    {
      float frac = 0.0f;
      if (ui.settingsIndex < 3) {
        frac = ui.volumes[ui.settingsIndex];
      } else if (ui.settingsIndex == 3) {
        frac = static_cast<float>(ui.difficulty) / 2.0f;
      } else if (ui.settingsIndex == kGraphicsRow) {
        frac = static_cast<float>(ui.graphicsPreset) /
               static_cast<float>(static_cast<int>(GraphicsPreset::kCount) - 1);
      } else if (ui.settingsIndex == kVsyncRow) {
        frac = ui.vsync ? 1.0f : 0.0f;
      } else if (ui.settingsIndex == kRiderRow) {
        const float last = static_cast<float>(riderblob::kOutfitCount - 1);
        const int clamped = std::max(0, std::min(ui.riderOutfit, riderblob::kOutfitCount - 1));
        frac = last > 0.0f ? static_cast<float>(clamped) / last : 0.0f;
      }
      drawDial(hud, panelX + panelW - w * 0.10f, panelY + h * 0.115f, h * 0.052f, frac);
    }
    hud.rect(panelX + w * 0.04f, panelY + h * 0.205f,
             panelW - w * 0.08f, 1.5f, kInkMuted);

    // Eight rows (DIFFICULTY, GRAPHICS, VSYNC, RIDER, BACK), sized to fit cleanly.
    const float rowH = h * 0.052f;
    const float rowStart = panelY + h * 0.215f;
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
    // The pause screen, in the same dial motif as the main menu.
    const DialMenu menu{kPauseItems, kPauseCount, ui.pauseIndex, "SESSION",
                        "RIDE PAUSED", "TAKE A BREATHER", "YOUR RUN IS ON HOLD"};
    drawDialMenu(hud, w, h, scale, ui.gamepad, menu);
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
  const float panelH = h * 0.60f;
  const float panelX = (w - panelW) * 0.5f;
  const float panelY = h * 0.17f;
  angularPanel(hud, panelX, panelY, panelW, panelH, kInkPanel, h * 0.035f);
  const float logoSize = std::min(w * 0.20f, h * 0.25f);
  drawLogoShowcase(hud, w * 0.5f, h * 0.34f, logoSize);
  centered(hud, w, h * 0.515f, scale + 2.0f, kInkWhite, "LOADING", false);
  centered(hud, w, h * 0.595f, scale + 1.0f, kInkAccent, ui.mapName, false);

  const float barW = w * 0.38f;
  const float barH = 4.0f * scale;
  const float barX = (w - barW) * 0.5f;
  const float barY = h * 0.685f;
  const float progress =
      clamp01(1.0f - ui.loadingTimer / std::max(ui.loadingTotal, 1e-3f));
  angularPanel(hud, barX, barY, barW, barH, kInkMuted, barH * 0.7f);
  if (progress > 0.0f) {
    angularPanel(hud, barX, barY, barW * progress, barH, kInkAccent,
                 std::min(barH * 0.7f, barW * progress * 0.2f));
  }

  centered(hud, w, h * 0.84f, tipScale, kInkGrey,
           ui.gamepad ? "R STICK SPIN   LB TUCK   A HOP"
                      : "ARROWS FLY   Q/E SPIN   SPACE HOP",
           false);

  hud.end();
}

}  // namespace trails
