#pragma once

#include "ar_parking/cell_occupancy.hpp"

namespace ar_parking
{

enum class ColumnAction { kEnter, kPass, kStop };

// k열 기한(그 열로 꺾을 수 있는 마지막 순간)의 결정. 설계 8절
//   빔 → 진입, 막힘 → 지나감, 애매 → 다음 열보다 덜 막혀 보일 때만 진입 (같으면 관통 빔이 많은 쪽).
//   마지막 3열: 막힘이 아니면 진입, 막힘이면 정지 (전진만 하므로 더 볼 칸이 없다)
inline ColumnAction decide_at_deadline(const CellOccupancy & occ, int col)
{
  const CellState st = occ.state(col);
  if (col >= 3) {return st == CellState::kBlocked ? ColumnAction::kStop : ColumnAction::kEnter;}
  if (st == CellState::kFree) {return ColumnAction::kEnter;}
  if (st == CellState::kBlocked) {return ColumnAction::kPass;}
  const CellStats & a = occ.stats(col), & b = occ.stats(col + 1);
  if (a.hit_ratio() >= occ.params().blocked_ratio) {return ColumnAction::kPass;}
  if (a.hit_ratio() < b.hit_ratio()) {return ColumnAction::kEnter;}
  if (a.hit_ratio() == b.hit_ratio() && a.through_beams > b.through_beams) {return ColumnAction::kEnter;}
  return ColumnAction::kPass;
}

// 미리 결정: first_open_col 부터, 앞 열이 모두 막힘이고 그 열이 빔인 첫 열. 없으면 0.
// first_open_col 앞의 열은 이미 지나친 열이라 보지 않는다.
// 막힌 칸이 하나도 확인 안 됐으면 정하지 않는다: 라이다가 LIMO 를 실제로 잡는다는 증거가 없으면
// (전부 0 인 고장 스캔 등) "점이 없다"를 믿지 않고 기한 규칙으로 넘긴다
inline int early_choice(const CellOccupancy & occ, int first_open_col)
{
  bool any_blocked = false;
  for (int col = 1; col <= 3; ++col) {
    any_blocked = any_blocked || occ.state(col) == CellState::kBlocked;
  }
  if (!any_blocked) {return 0;}
  for (int col = first_open_col; col <= 3; ++col) {
    const CellState st = occ.state(col);
    if (st == CellState::kFree) {return col;}
    if (st != CellState::kBlocked) {return 0;}
  }
  return 0;
}

}  // namespace ar_parking
