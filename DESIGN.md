---
name: KR810 Control
description: Dark operator console for a Kassow KR810 pick-and-place cell, where color carries state, not decoration.
colors:
  console-black: "#0e1116"
  panel-graphite: "#161a21"
  raised-graphite: "#1d222b"
  hover-graphite: "#252b36"
  seam: "#2a313c"
  seam-strong: "#3a4351"
  ink: "#e7eaf0"
  ink-muted: "#8a94a3"
  ink-faint: "#5f6878"
  log-ink: "#c9d1dc"
  signal-blue: "#3b82f6"
  signal-blue-hover: "#5b97f8"
  go-green: "#22c55e"
  go-green-hover: "#3ad070"
  go-green-ink: "#06210f"
  hold-amber: "#f59e0b"
  hold-amber-hover: "#f7ad33"
  hold-amber-ink: "#2a1a00"
  fault-red: "#ef4444"
  fault-red-hover: "#f26363"
  state-ok-text: "#86efac"
  state-ok-bg: "#0f2a1b"
  state-ok-border: "#1f5a37"
  state-warn-text: "#fcd34d"
  state-warn-bg: "#2b2210"
  state-warn-border: "#5c4718"
  state-bad-text: "#fca5a5"
  state-bad-bg: "#2d1414"
  state-bad-border: "#6b2626"
  state-busy-text: "#67e8f9"
  state-busy-bg: "#0b2930"
  state-busy-border: "#155e69"
  state-idle-text: "#aeb6c2"
typography:
  headline:
    fontFamily: "Inter, Segoe UI, Ubuntu, Noto Sans, sans-serif"
    fontSize: "17px"
    fontWeight: 800
  title:
    fontFamily: "Inter, Segoe UI, Ubuntu, Noto Sans, sans-serif"
    fontSize: "16px"
    fontWeight: 800
  body:
    fontFamily: "Inter, Segoe UI, Ubuntu, Noto Sans, sans-serif"
    fontSize: "13px"
    fontWeight: 400
  body-small:
    fontFamily: "Inter, Segoe UI, Ubuntu, Noto Sans, sans-serif"
    fontSize: "12px"
    fontWeight: 400
  label:
    fontFamily: "Inter, Segoe UI, Ubuntu, Noto Sans, sans-serif"
    fontSize: "11px"
    fontWeight: 700
  numeric-large:
    fontFamily: "JetBrains Mono, Ubuntu Mono, DejaVu Sans Mono, monospace"
    fontSize: "15px"
    fontWeight: 700
  numeric:
    fontFamily: "JetBrains Mono, Ubuntu Mono, DejaVu Sans Mono, monospace"
    fontSize: "13px"
    fontWeight: 600
  log:
    fontFamily: "JetBrains Mono, Ubuntu Mono, DejaVu Sans Mono, monospace"
    fontSize: "12px"
    fontWeight: 400
rounded:
  checkbox: "4px"
  badge: "7px"
  control: "8px"
  card: "10px"
  chip: "12px"
spacing:
  tight: "4px"
  snug: "6px"
  base: "10px"
  card-x: "14px"
  card-y: "12px"
  window-x: "12px"
  window-y: "10px"
components:
  button-neutral:
    backgroundColor: "{colors.raised-graphite}"
    textColor: "{colors.ink}"
    rounded: "{rounded.control}"
    padding: "7px 12px"
  button-neutral-hover:
    backgroundColor: "{colors.hover-graphite}"
  button-primary:
    backgroundColor: "{colors.signal-blue}"
    textColor: "#ffffff"
    rounded: "{rounded.control}"
    padding: "7px 12px"
  button-primary-hover:
    backgroundColor: "{colors.signal-blue-hover}"
  button-start:
    backgroundColor: "{colors.go-green}"
    textColor: "{colors.go-green-ink}"
    rounded: "{rounded.control}"
    padding: "7px 12px"
    height: "34px"
  button-start-hover:
    backgroundColor: "{colors.go-green-hover}"
  button-abort:
    backgroundColor: "{colors.hold-amber}"
    textColor: "{colors.hold-amber-ink}"
    rounded: "{rounded.control}"
    padding: "7px 12px"
    height: "34px"
  button-abort-hover:
    backgroundColor: "{colors.hold-amber-hover}"
  button-reset:
    backgroundColor: "{colors.signal-blue}"
    textColor: "#ffffff"
    rounded: "{rounded.control}"
    padding: "7px 12px"
    height: "46px"
  button-stop:
    backgroundColor: "{colors.raised-graphite}"
    textColor: "{colors.hold-amber}"
    rounded: "{rounded.control}"
    padding: "4px 8px"
  button-ghost:
    backgroundColor: "transparent"
    textColor: "{colors.ink-muted}"
    rounded: "{rounded.control}"
    padding: "7px 12px"
  button-disabled:
    backgroundColor: "{colors.raised-graphite}"
    textColor: "{colors.ink-faint}"
  card:
    backgroundColor: "{colors.panel-graphite}"
    rounded: "{rounded.card}"
    padding: "12px 14px 14px 14px"
  chip-ok:
    backgroundColor: "{colors.state-ok-bg}"
    textColor: "{colors.state-ok-text}"
    rounded: "{rounded.chip}"
    padding: "4px 11px"
  chip-warn:
    backgroundColor: "{colors.state-warn-bg}"
    textColor: "{colors.state-warn-text}"
    rounded: "{rounded.chip}"
    padding: "4px 11px"
  chip-bad:
    backgroundColor: "{colors.state-bad-bg}"
    textColor: "{colors.state-bad-text}"
    rounded: "{rounded.chip}"
    padding: "4px 11px"
  chip-busy:
    backgroundColor: "{colors.state-busy-bg}"
    textColor: "{colors.state-busy-text}"
    rounded: "{rounded.chip}"
    padding: "4px 11px"
  chip-idle:
    backgroundColor: "{colors.raised-graphite}"
    textColor: "{colors.state-idle-text}"
    rounded: "{rounded.chip}"
    padding: "4px 11px"
  state-pill:
    typography: "{typography.title}"
    rounded: "{rounded.control}"
    padding: "10px 12px"
  input:
    backgroundColor: "{colors.console-black}"
    textColor: "{colors.ink}"
    rounded: "7px"
    padding: "5px 8px"
  tab:
    backgroundColor: "transparent"
    textColor: "{colors.ink-muted}"
    padding: "9px 14px"
  tab-selected:
    textColor: "{colors.ink}"
---

# Design System: KR810 Control

<!-- Source of truth in code: kr810_gui/ui/theme.py (tokens + one global Qt style sheet). Widgets choose a look through Qt dynamic properties (variant, size, state, segment) and objectName, never inline style sheets. -->

## Overview

**Creative North Star: "The Control Room Console"**

KR810 Control is a quiet dark console that sits next to a moving robot. At rest it is almost monochrome: graphite panels on near-black, separated by thin seams rather than shadows, with muted grey labels and exact monospaced numerals. Color is held back so that when it appears it means something. Green says connected, ready, or go. Amber says interrupted, simulated, or needs attention. Blue says this is selected or this is the action. Red says something is wrong.

It is a dense, single-window desktop layout built for an operator whose eyes keep moving between the screen and the cell. A header strip carries identity, connection chips, the software command gate, and the abort action. Below it, three columns hold process state and live positions on the left, the 3D model in the center, and tabbed task controls on the right. A full-width log runs along the bottom. Nothing animates for its own sake, and nothing is decorated.

Components are firm and unambiguous. The few decisive actions (start, abort, save a pose, apply a route) get solid fills. Everything else stays neutral or ghost, so the decisive actions read at a glance. A state is always written in words as well as color.

**Key Characteristics:**
- Near-black canvas with three graphite surface steps; depth comes from tone, never shadow.
- Five-state semantic system (ok / warn / bad / busy / idle), each a tinted text + background + border triplet.
- Monospaced numerals for every live machine value (joints, TCP, cycle stats, log).
- Uppercase muted card titles as the only section ornament.
- Vietnamese operator labels; type must cover full Vietnamese diacritics.

## Colors

A graphite-and-ink neutral base with four signal hues that only ever encode state or action.

### Primary
- **Signal Blue** (`signal-blue`): the action and selection color. Primary buttons ("Về HOME", "Lưu vị trí hiện tại → A", "Áp dụng & lưu"), the checked segment in segmented controls (A → B / B → A, Chạy ngay / Chờ tín hiệu MQTT), the selected tab underline, focused input borders, checked checkboxes, slider fill, and text selection.

### Secondary
- **Go Green** (`go-green`, with dark `go-green-ink` text): the "proceed" color. The BẮT ĐẦU start button and the outline of the ĐIỀU KHIỂN toggle when it is on. Its tinted state triplet (`state-ok-*`) marks connected / live / taught / ready chips and badges.
- **Hold Amber** (`hold-amber`, with dark `hold-amber-ink` text): the "interrupt or take care" color. The DỪNG TÁC VỤ abort button, the GIẢ LẬP OFFLINE chip, and every `warn` state.

### Tertiary
- **Fault Red** (`fault-red`): reserved for faults. In practice it appears only as the tinted `state-bad-*` triplet on chips, badges, pills, and banners. A `danger` button variant exists in the style sheet but no screen uses it.
- **Running Cyan tint** (`state-busy-*`): a running process, an active step, a waiting MQTT trigger. Deliberately cyan, not blue, so "running" never reads as the Signal Blue "selected / action" color.

### Neutral
- **Console Black** (`console-black`): window background, and the recessed wells of inputs, tables, and the log.
- **Panel Graphite** (`panel-graphite`): cards and the header strip.
- **Raised Graphite** (`raised-graphite`): neutral buttons, unchecked segments, table headers, the idle chip.
- **Hover Graphite** (`hover-graphite`): neutral button hover, tooltips, and table selection.
- **Seam / Seam Strong** (`seam`, `seam-strong`): 1px card borders and dividers; stronger borders on buttons, inputs, and scrollbar handles.
- **Ink / Ink Muted / Ink Faint** (`ink`, `ink-muted`, `ink-faint`): primary text; labels, hints, card titles, and inactive tabs; disabled text.
- **Log Ink** (`log-ink`): slightly softened text for the monospaced log.

### Named Rules
**The Red Is Not A Button Rule.** Fault Red never fills a control the operator presses. Software ABORT is not an emergency stop, so DỪNG TÁC VỤ is Hold Amber. Nothing on screen may look like the robot's physical E-STOP.

**The Color Means State Rule.** Every hue outside the graphite neutrals encodes a state or an action. No color is used for decoration, branding, or grouping.

**The Words Too Rule.** A state chip, badge, pill, or banner always carries its meaning in text ("Kết nối", "✓ sẵn sàng", "chưa có"). Color only reinforces it.

## Typography

**UI Font:** Inter (falls back to Segoe UI, Ubuntu, Noto Sans, sans-serif)
**Numeric/Log Font:** JetBrains Mono (falls back to Ubuntu Mono, DejaVu Sans Mono, monospace)

**Character:** a plain humanist sans for labels and copy, and a fixed-width face for anything a machine measured. Weight, not size, carries the hierarchy: the scale only runs from 11px to 17px.

Neither Inter nor JetBrains Mono is installed on the current lab machine, so the UI actually renders in the fallback stack (DejaVu/Ubuntu). Any font change must keep full Vietnamese diacritic coverage.

### Hierarchy
- **Headline** (800, 17px): the "KR810 Control" app title in the header.
- **Title** (800, 16px): the process state pill ("Sẵn sàng").
- **Body** (400–700, 13px): the global default. Buttons are 600; tabs, segments, and section labels are 700. Large buttons step up to 14px.
- **Body Small** (400, 12px): hints, muted descriptions, the subtitle, chips (700), and small buttons.
- **Label** (700, 11px, uppercase via code): card titles ("TRẠNG THÁI QUY TRÌNH") and table headers, in Ink Muted.
- **Numeric Large** (mono 700, 15px): TCP X/Y/Z and cycle-history summary figures.
- **Numeric** (mono 600, 13px): joint J1–J7 values, right-aligned with an explicit sign (`+90.00`).
- **Log** (mono 400, 12px): the Nhật ký log.

### Named Rules
**The Measured Value Rule.** Any number that came from the robot, KORD, or telemetry is set in the mono stack, right-aligned in its column, and given a fixed number of decimals and an explicit sign.

## Layout

A fixed-structure desktop window: default size about 96% × 94% of the screen, capped at 1600 × 960, with a 1120 × 680 minimum.

- **Window:** 12px horizontal / 10px vertical outer margin; 10px gap between all major regions.
- **Header strip:** identity (title + eliding subtitle), then the ROS 2 · KORD · MQTT · TP status chips and the GIẢ LẬP OFFLINE marker, a stretch, then the ĐIỀU KHIỂN toggle and DỪNG TÁC VỤ (with its "Không phải E-STOP" caption) on the far right. It must fit at the 1120px minimum without overlap. Below 1200px the header compacts: tighter chip padding, "OFFLINE" instead of "GIẢ LẬP OFFLINE", and the Camera chip without "giả lập". The warn colour, tooltip and overlay still mark simulation.
- **Body:** three columns.
  - *Status column* (262–312px, scrolls vertically): process pill, elapsed line, Vietnamese banner, the six-row cycle stepper, then joints and TCP.
  - *Khung cảnh trạm* (takes all remaining width): a 3D | Camera segmented switch over a stacked view.
  - *Tab column* (392px): Vận hành · Thủ công · MQTT · Lịch sử. Vận hành scrolls its configuration (Điều kiện chạy, ① ② ③, speeds) above a **pinned action footer** holding Start, RESET and the start hint.
- **Footer:** the full-width log card. It collapses to a single latest-line strip when the window is shorter than 800px, until the operator toggles it.
- **Cards:** 14px horizontal padding, 12px top, 14px bottom, 8px internal spacing by default. Grids of values use 10px column / 4px row gaps.
- Tab content is a vertical stack of cards, numbered ① ② ③ when the order is a procedure (taught points → direction → start mode).

**The Fixed Stations Rule.** The header actions, the status column, the action footer and the log never move or hide. Operators find the abort action, the current state and Start/RESET in the same place at every tested size (1120 × 680, 1280 × 720, 1500 × 900).

**The Pinned Decision Rule.** The decisive action of a tab never scrolls out of view. Configuration may scroll; Start/RESET may not.

## Elevation & Depth

The system is completely flat. There are no shadows anywhere. Depth comes from tonal layering: Console Black is the floor and also the recessed wells (inputs, log, tables); Panel Graphite is a card; Raised Graphite is an interactive surface; Hover Graphite is the response to the pointer. Every surface edge is a 1px Seam border.

**The No Shadow Rule.** Do not add drop shadows or glows. To lift something, step it one tone up the graphite ladder and give it a seam.

## Shapes

Softly rounded rectangles throughout, with the radius growing with the size of the container: checkboxes 4px, badges 7px, inputs 7px, buttons/banners/pills/log/tables 8px, cards and the header 10px. Chips use a 12px radius, which reads as a full capsule at their height. Segmented controls round only their outer corners (8px) and stay square between segments. Tabs have no box at all, just a 2px bottom rule when selected. The slider handle is the only circle.

## Components

### Buttons
- **Shape:** gently rounded (8px), 7px × 12px padding, minimum 22px tall, weight 600. Pointing-hand cursor on every button.
- **Neutral (default):** Raised Graphite fill, Seam Strong border; hover steps to Hover Graphite, pressed to Seam.
- **Primary:** solid Signal Blue with white text, for the main constructive action in a card.
- **Start:** solid Go Green with dark green ink, weight 800, large size (34px min height, 14px text). Only BẮT ĐẦU uses it.
- **Abort:** solid Hold Amber with dark amber ink, weight 800, large, 144px minimum width, pinned in the header with a "Không phải E-STOP" caption beneath.
- **Reset:** solid Signal Blue, weight 800, 46px tall. RESET is a ghost `sm` button in the action footer until the process is ERROR / ABORTED; then it takes the start button's place and weight.
- **Stop:** Raised Graphite with a Hold Amber border and text. For stopping a manual motion (Dừng jog).
- **Ghost:** transparent with a Seam border and Ink Muted text; hover fills Raised Graphite and brightens the text. Used for secondary tools (Xóa, Làm mới, Mặc định, Chạy thử…).
- **Disabled:** every filled variant collapses to Raised Graphite with Ink Faint text, so a disabled start button can't be mistaken for an available one.
- **Sizes:** `lg` (34px / 14px) for decisive actions, `sm` (4px × 8px / 12px) for inline tools, `jog` (17px / 800) for the jog pad arrows.

### Enable Toggle (signature)
The ĐIỀU KHIỂN checkable button in the header: at least 140 × 30px, weight 800. Off is neutral graphite with the text "ĐIỀU KHIỂN: TẮT". On is an **outline**: dark green fill, 2px Go Green border, light green text. It is never a solid green lamp, because a software gate must not look like a "safe" signal. Its tooltip states that it is a software command gate, not a safety enable.

### Segmented Control
A row of checkable neutral buttons with square inner corners. The checked segment fills Signal Blue with white text; unchecked segments use Ink Muted. Used for exclusive choices like direction and start mode.

### Chips, Badges, Pills, Banners (state family)
All four take a `state` of ok / warn / bad / busy / idle and use that state's text / background / 1px border triplet.
- **Status chip:** capsule (12px) holding a painted 12px status lamp, a fixed title and a value ("ROS 2  Live"). Header connection chips. The tooltip carries data age and source.
- **Camera chip:** a Status chip that stays hidden until a vision source runs. Values: "15 fps", "15 fps · giả lập" (warn), "Hết nguồn", "Lỗi", "Dừng". The tooltip states "Chỉ quan sát — không điều khiển robot".
- **Chip:** capsule (12px), 4px × 11px, 12px/700, text only. The offline marker.
- **Badge:** 7px radius, two-line centered label. Taught-point readiness in teaching order (A, A', B, B'), worded "đã dạy" / "chưa có".
- **Pill:** 8px radius, 16px/800, centered. The single process-state readout at the top of the status column.
- **Banner:** 8px radius, 8px × 10px, weight 600, wrapping. Inline route or process messages; hidden when empty.

### Cards / Containers
- **Corner Style:** 10px.
- **Background:** Panel Graphite with a 1px Seam border, no shadow.
- **Title:** optional uppercase Label in Ink Muted as the first row.
- **Internal Padding:** 14 / 12 / 14 / 14px, 8px gap.

### Inputs / Fields
- **Style:** recessed Console Black well, Seam Strong border, 7px radius, 5px × 8px padding. Spin-box steppers are 18px Raised Graphite strips.
- **Focus:** the border turns Signal Blue; no glow.
- **Disabled:** Ink Faint text.
- **Checkbox:** 16px square, 4px radius, Signal Blue when checked.

### Navigation (tabs)
Text-only tabs: 9px × 14px, weight 700, Ink Muted. Hover brightens to Ink. Selected is Ink with a 2px Signal Blue underline. The tab pane is borderless and transparent.

### Status Mark (signature)
A 14px painted indicator in one 1.6px stroke: check (ok), cross (bad), bar-and-dot (warn), filled dot (busy), dash (pending / idle). It is never a Unicode glyph. It always sits beside words.

### Run Conditions Panel (signature)
"Điều kiện chạy" card at the top of Vận hành: a state Banner summary, then one row per *existing* check (mark · label · right-aligned elided detail, full backend text in the tooltip), then the caption "Chỉ là điều kiện phần mềm…". Preflight-only checks render as *pending*, never as passed. The summary reports a running task before anything else and never uses the word "an toàn".

### Cycle Stepper (signature)
Six rows (preflight + steps 1–5), plus a seventh "Gửi tín hiệu hoàn tất" row for MQTT cycles, in the status column: mark, numbered title (12px; pending rows are muted, the active row is Running Cyan 700, the failed row is fault text 700), a muted 11px sub-line, and a right-aligned mono step time. Titles follow the running direction (A → B or B → A). When the robot completed but the MQTT completion publish failed (structured event `CONVON_PUBLISH_FAILED`), steps 0–5 stay done and only the completion row is marked failed.

### Action Footer
A Panel Graphite card with a Seam Strong border, 14 / 12px padding, pinned under the Vận hành scroll area. Holds Start (46px), RESET and the centered start hint.

### Cell View and Camera View
A segmented `sm` switch (Mô hình 3D | Camera) above a stacked view. The VTK scene background is Raised Graphite, not Console Black, so the dark KR810 links stay legible; camera presets sit at 1.15 × the scene span. The camera view paints frames letter-boxed on Console Black, with detection boxes in Running Cyan (2px) and a label tag (`class 0.91`). An empty source explains that vision is observer-only. A one-line overlay (source · detector · fps · latency) sits at the top right in the chip's state colour; simulated data is tagged "GIẢ LẬP" and drawn in Hold Amber, never healthy green.

### Data: Log and History Table
- **Log:** Console Black well, Seam border, 8px radius, mono 12px in Log Ink. Each line is clock · level tag (LỖI / CHÚ Ý / XONG in that state's text color) · first line, plus a muted "(+n dòng)" link for multi-line messages that expands the full text in place ("(thu gọn)" collapses it). A segmented "Tất cả | Cảnh báo && lỗi n" filter, plus Thu gọn / Mở rộng and Xóa.
- **Table:** Console Black with Panel Graphite alternating rows, Seam gridlines. Headers are Raised Graphite with 11px/700 Ink Muted text. Selection is Hover Graphite, so the text stays legible. Columns fit the tab (no horizontal scroll), with the last column stretching. Time shows HH:MM:SS (full date in the tooltip), and the failed step shows "Bước n/5".
- **Scrollbars and spin arrows** are themed: Seam Strong handles on a transparent track (vertical and horizontal), and SVG chevrons in `ui/assets/`.

## Do's and Don'ts

### Do:
- **Do** take every color from `kr810_gui/ui/theme.py` tokens and choose a look through `variant` / `size` / `state` properties or an `objectName`. New looks go in `STYLE_SHEET`, not in `setStyleSheet` calls on individual widgets.
- **Do** use `set_state(widget, "ok" | "warn" | "bad" | "busy" | "idle")` for anything that reports status, and write the state in words.
- **Do** derive any readiness or progress row from a check the application already performs; show checks that cannot be evaluated yet as *pending*.
- **Do** escape `&` as `&&` in every button and segment label (Qt mnemonics).
- **Do** keep exactly one solid-filled decisive action per card. Everything else in the card is neutral or ghost.
- **Do** mark simulated or offline context in Hold Amber (the GIẢ LẬP OFFLINE chip) wherever results could be mistaken for the real cell.
- **Do** set live machine values in the mono stack with a fixed number of decimals and an explicit sign.

### Don't:
- **Don't** fill any button with Fault Red, and don't style DỪNG TÁC VỤ, ĐIỀU KHIỂN, or anything else to resemble an emergency stop.
- **Don't** use color as the only carrier of state, and don't use Unicode glyphs (● ■ ✓) as icons; use the painted Status Mark.
- **Don't** claim the cell is safe or ready in any summary. Wording stays at "điều kiện phần mềm".
- **Don't** add shadows, glows, gradients, or decorative color.
- **Don't** move or hide the header actions, the status column, or the log to make room for something else.
- **Don't** hard-code hex values outside `theme.py`. The 3D viewer fallback is styled through `QLabel#ViewerMessage` in the application style sheet.
