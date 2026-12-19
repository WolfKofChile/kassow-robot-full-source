# Warehouse cell commands (replace the item-code table)

Status: approach approved by the operator (2026-12-18). Demo: `2026-12-18-warehouse-cell-demo.html` (Cách 1).

## Why

The warehouse expects fixed 12-character commands. The operator currently types each one by hand in the "Mã hàng" table. The saved table even has export and import swapped. Import now also needs an RFID command first. The operator wants to pick a cell and let the app build every command.

## The warehouse format (from the operator)

The cell is 4 characters: station letter + side (`L` = left, `R` = right) + cell number in 2 digits. Example `GR70`. Cell 5 is written `05`.

| Command | Characters | Example (station 7, cell GR70) |
|---|---|---|
| RFID write | `0000` + cell + `0000` | `0000GR700000` |
| Export | `0` (server command) + station digit + `2` + `0` (none) + source cell + `0000` | `0720GR700000` |
| Import | `0` + station digit + `1` + `0` + `0000` + destination cell | `07100000GR70` |

Feedback from the AGV/warehouse starts with `1`. Character 4 is `1` for success and `2` for error. The app does not read feedback yet.

## Goals

- XUẤT HÀNG sends the export command for the chosen cell.
- NHẬP HÀNG sends the RFID command, then the import command right after, with no wait for a reply.
- The operator only chooses Left/Right and types a cell number. Station letter, station number, topic and sensor wait are set once in the MQTT tab.
- The exact messages are shown before the run, in the run tab and in the confirmation dialog.

## Non-goals

- Reading warehouse feedback (`1…` messages) or acting on it.
- Named items or per-item tables (Cách 2 was not chosen).
- Any change to the conveyor signals (CONVOFF/CONVON), the arming order, or the "Kho tự gửi lệnh" mode, beyond renaming.

## Anti-goals

- A command sent for a cell other than the one shown in the confirmation dialog.
- An import command sent after an ABORT/RESET that happened between the two messages.

## Design

**Settings (tab MQTT, card "Kho")**

The card replaces the "Mã hàng" card. Its fields:
- Mode: "App gửi lệnh" / "Kho tự gửi lệnh".
- Chữ trạm: one letter A–Z, stored uppercase.
- Số trạm: one digit 1–9.
- Topic gửi lệnh: same validation as today.
- Chờ cảm biến tối đa: same range as today.
- Lưu button.

The settings are stored in `warehouse.json` in the process directory. On first load, if `warehouse.json` is missing and `process_codes.json` exists, the mode, topic and wait are copied from the old file and its code rows are ignored. The old file is left on disk. Defaults are letter `G`, station `7`, empty topic and wait 180 s. The file also keeps `last_cell` (side and number), so the run tab opens on the cell used last time.

**Run tab (Công việc)**

For XUẤT/NHẬP in app mode, the "Mã hàng" row becomes "Ô kho":
- a Trái/Phải switch, a number box from 1 to 99, and the cell name in large text (`GR70`);
- a "Sửa trạm" button that opens the MQTT tab;
- under the row, a muted monospace line with the messages, e.g. `Gửi: 0000GR700000 → 07100000GR70`.

The row is hidden for KHÁC and in warehouse mode. The start button reads `NHẬP HÀNG  ô GR70`. The confirmation title is `NHẬP HÀNG ô GR70?`. Its line is `App gửi 0000GR700000 (RFID) rồi 07100000GR70.`; for export it is `App gửi 0720GR700000.`. When a start is accepted, the cell is saved as `last_cell`.

**Sending**

The point where the app sends is the same as today: after the gripper opens and the CONVOFF wait is armed. The messages go to the topic in order. For import, the app waits 0.5 s between the two messages. This guards a receiver that keeps only the latest value of a topic, and it is a constant in settings. Before the second message the app checks for ABORT/RESET and sends nothing more if either happened. If any publish fails, the flow fails ("gửi lệnh kho thất bại") and the remaining messages are not sent. Each message is logged: `MQTT gửi: MASTER -> 0000GR700000 (RFID)`. The run step reads "Gửi lệnh kho, chờ cảm biến" and shows the detail `đã gửi lệnh ô GR70`.

**Safety checks kept**

- A start refuses when the settings are invalid, the topic is empty, or a generated message equals a conveyor signal.
- The confirmed plan must equal the plan at start. That now includes the messages, so a change of station between the dialog and the start refuses.

## Approaches considered

1. Pick the cell at run time (chosen): the fewest steps and nothing to remember. The cost is that there are no item names.
2. A table of item name → cell: suits fixed storage, but needs editing whenever goods move.
3. Free text cell field ("R70"): easier to mistype than a switch plus a number.

## Left to the builder

Widget layout details, internal names, the test structure, and the history panel's display of the cell (it keeps the `code` key, which now holds the cell name).
