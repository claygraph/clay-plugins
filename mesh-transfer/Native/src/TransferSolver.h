#pragma once

#include "TransferCorrespondenceMap.h"
#include "TransferTypes.h"

namespace clay::transfer {

TransferRevisionFingerprint BuildTransferFingerprint(
    const TransferMeshSnapshot& source,
    const TransferMeshSnapshot& target);

TransferSolveResult SolveTransferCorrespondence(
    const TransferSolveRequest& request);

} // namespace clay::transfer
