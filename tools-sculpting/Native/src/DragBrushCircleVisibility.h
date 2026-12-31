#pragma once

namespace clay {

constexpr bool ShouldDrawDragBrushCircle(bool isStroking) {
    return !isStroking;
}

} // namespace clay
