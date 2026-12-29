#include "matchload_paths.hpp"
#include "b2b.hpp"

namespace matchload {

void build_paths(Loader side, int existing, Pair& out) {
  out.goal.count = out.loader.count = 0;
  out.goal.overflow = out.loader.overflow = false;

  if (existing < 0 || existing > cfg::last_existing)
    return;

  if (side == Loader::left) {
    out.goal.b2b_move(-8.9, -29.8, 186, 80);
    out.loader.b2b_move(0, 0, 0, 80);
  } else {
    out.goal.b2b_move(8.9, -29.8, 174, 80);
    out.loader.b2b_move(0, 0, 0, 80);
  }
}

}  // namespace matchload