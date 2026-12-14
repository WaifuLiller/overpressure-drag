// Pose-override helpers on a copy of a skeleton, by parent index. No game headers: the adapter turns the game's
// pParent pointers into indices (guarded, DESIGN §2) and copies matrices in and out.
// Matrices are in model space (the space of the game's sSkeletonNode::matGlobal).
#pragma once
#include "rdmath.h"

namespace rd {

constexpr int kRootParent = -1; // parent is the skeleton's dummy root

// Every parent is kRootParent or in [0, n), and following parents from any node reaches the root in < n steps.
bool ValidateParents(const int* parent, int n);

// global[i] = global[parent] · local[i] for every node with pinned[i] == false; pinned nodes keep their global.
// rootParent: global of the dummy root. Parents need not come before children. Requires ValidateParents.
void RecomputeGlobals(const int* parent, int n, const Mat34* local, const bool* pinned, const Mat34& rootParent,
                      Mat34* global);

// skin[i] = global[i] · invBind[i] (the game's nodeMatrices).
void SkinMatrices(const Mat34* global, const Mat34* invBind, int n, Mat34* skin);

} // namespace rd
