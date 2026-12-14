#include "skeleton.h"

#include <cmath>

namespace rd {

bool ValidateParents(const int* parent, int n)
{
    if (n <= 0) {
        return false;
    }
    for (int i = 0; i < n; ++i) {
        int p = parent[i], steps = 0;
        while (p != kRootParent) {
            if (p < 0 || p >= n || ++steps >= n + 1) {
                return false; // out of range, or a cycle
            }
            p = parent[p];
        }
    }
    return true;
}

namespace {

// state: 0 = not done, 1 = done
void Resolve(int i, const int* parent, const Mat34* local, const bool* pinned, const Mat34& rootParent,
             Mat34* global, unsigned char* state)
{
    if (state[i]) {
        return;
    }
    if (!pinned[i]) {
        int p = parent[i];
        if (p != kRootParent) {
            Resolve(p, parent, local, pinned, rootParent, global, state); // depth < n (ValidateParents)
        }
        global[i] = Mul(p == kRootParent ? rootParent : global[p], local[i]);
    }
    state[i] = 1;
}

} // namespace

void RecomputeGlobals(const int* parent, int n, const Mat34* local, const bool* pinned, const Mat34& rootParent,
                      Mat34* global)
{
    unsigned char state[256] = {};
    if (n > 256) {
        return; // ponytail: fixed scratch; the game caps skeletons far below this (64)
    }
    for (int i = 0; i < n; ++i) {
        Resolve(i, parent, local, pinned, rootParent, global, state);
    }
}

void SkinMatrices(const Mat34* global, const Mat34* invBind, int n, Mat34* skin)
{
    for (int i = 0; i < n; ++i) {
        skin[i] = Mul(global[i], invBind[i]);
    }
}

} // namespace rd
