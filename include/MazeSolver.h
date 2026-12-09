#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "Config.h"

struct GraphNode {
    float   x;
    float   y;
    int8_t  nbr[4];        // Neighbor node index for heading 0(N),1(E),2(S),3(W); -1 if none
    float   edgeDist[4];   // Distance in mm to neighbor
    bool    openDir[4];    // True if physical white branch exists in this direction
    bool    visitedDir[4]; // True if bot already traversed this outgoing branch
};

class MazeSolver {
public:
    PathStep  rawPath[MAX_PATH_STEPS];
    uint16_t  rawCount = 0;

    PathStep  optPath[MAX_PATH_STEPS];
    uint16_t  optCount = 0;

    GraphNode nodes[MAX_GRAPH_NODES];
    uint16_t  nodeCount = 0;
    int16_t   curNode   = 0;
    int16_t   endNode   = -1;

    int8_t    curHeading = 0; // 0=N, 1=E, 2=S, 3=W
    float     curX = 0.0f;
    float     curY = 0.0f;

    float     rawTotalMm = 0.0f;
    float     optTotalMm = 0.0f;

    void resetAll(bool clearFlashToo = false) {
        rawCount   = 0;
        optCount   = 0;
        nodeCount  = 0;
        curNode    = 0;
        endNode    = -1;
        curHeading = 0;
        curX       = 0.0f;
        curY       = 0.0f;
        rawTotalMm = 0.0f;
        optTotalMm = 0.0f;
        initStartNode();

        if (clearFlashToo) {
            Preferences p;
            p.begin("projectx_path", false);
            p.clear();
            p.end();
        }
    }

    void startNewDryRun() {
        rawCount   = 0;
        optCount   = 0;
        nodeCount  = 0;
        curNode    = 0;
        endNode    = -1;
        curHeading = 0;
        curX       = 0.0f;
        curY       = 0.0f;
        rawTotalMm = 0.0f;
        optTotalMm = 0.0f;
        initStartNode();
    }

    // ---------- HEADING & TURN CONVERSION ----------
    static int8_t turnToDelta(char t) {
        switch (t) {
            case 'S': return 0;
            case 'R': return 1;
            case 'B': return 2;
            case 'L': return 3;
            default:  return 0;
        }
    }

    static char deltaToTurn(int8_t d) {
        d = (d + 4) & 3;
        if (d == 0) return 'S';
        if (d == 1) return 'R';
        if (d == 2) return 'B';
        return 'L';
    }

    static float turnToAngleDeg(char t) {
        if (t == 'L') return -90.0f;
        if (t == 'R') return +90.0f;
        if (t == 'B') return +180.0f;
        return 0.0f;
    }

    // ---------- ADVANCE COORDINATES & RECORD STEP ----------
    void advancePosition(float distMm) {
        static const int8_t dx[4] = { 0,  1,  0, -1 };
        static const int8_t dy[4] = { 1,  0, -1,  0 };
        curX += dx[curHeading] * distMm;
        curY += dy[curHeading] * distMm;
    }

    int16_t registerOrSnapNode(float x, float y) {
        int16_t bestIdx = -1;
        float   bestD2  = NODE_SNAP_MM * NODE_SNAP_MM;
        for (uint16_t i = 0; i < nodeCount; i++) {
            float ddx = nodes[i].x - x;
            float ddy = nodes[i].y - y;
            float d2  = (ddx * ddx) + (ddy * ddy);
            if (d2 < bestD2) {
                bestD2  = d2;
                bestIdx = (int16_t)i;
            }
        }
        if (bestIdx >= 0) return bestIdx;
        if (nodeCount >= MAX_GRAPH_NODES) return curNode;

        int16_t idx = (int16_t)nodeCount++;
        nodes[idx].x = x;
        nodes[idx].y = y;
        for (int d = 0; d < 4; d++) {
            nodes[idx].nbr[d]        = -1;
            nodes[idx].edgeDist[d]   = 0.0f;
            nodes[idx].openDir[d]    = false;
            nodes[idx].visitedDir[d] = false;
        }
        return idx;
    }

    void linkNodes(int16_t u, int16_t v, int8_t dirUtoV, float distMm) {
        if (u < 0 || v < 0 || u == v) return;
        int8_t dirVtoU = (dirUtoV + 2) & 3;

        if (nodes[u].nbr[dirUtoV] == v) {
            nodes[u].edgeDist[dirUtoV] = 0.5f * (nodes[u].edgeDist[dirUtoV] + distMm);
            nodes[v].edgeDist[dirVtoU] = nodes[u].edgeDist[dirUtoV];
        } else {
            nodes[u].nbr[dirUtoV]      = v;
            nodes[u].edgeDist[dirUtoV] = distMm;
            nodes[v].nbr[dirVtoU]      = u;
            nodes[v].edgeDist[dirVtoU] = distMm;
        }
        nodes[u].openDir[dirUtoV]    = true;
        nodes[u].visitedDir[dirUtoV] = true;
        nodes[v].openDir[dirVtoU]    = true;
        nodes[v].visitedDir[dirVtoU] = true;
    }

    void pushRawStep(char turn, float distMm, int8_t arriveHeading) {
        if (rawCount < MAX_PATH_STEPS) {
            rawPath[rawCount].turn    = turn;
            rawPath[rawCount].heading = arriveHeading;
            rawPath[rawCount].distMm  = distMm;
            rawPath[rawCount].x       = (int16_t)roundf(curX);
            rawPath[rawCount].y       = (int16_t)roundf(curY);
            rawCount++;
            rawTotalMm += distMm;
        }
    }

    // ---------- DECIDE NEXT TURN AT JUNCTION (LSRB OR LOOP-SAFE DIJKSTRA DFS) ----------
    char decideAndRecord(float distMm, bool hasL, bool hasS, bool hasR, bool isEnd, uint8_t algoMode) {
        int8_t arriveHeading = curHeading;
        advancePosition(distMm);

        int16_t prevNode = curNode;
        int16_t nextNode = registerOrSnapNode(curX, curY);
        linkNodes(prevNode, nextNode, arriveHeading, distMm);
        curNode = nextNode;

        curX = nodes[curNode].x;
        curY = nodes[curNode].y;

        int8_t hL = (arriveHeading + 3) & 3;
        int8_t hS = arriveHeading;
        int8_t hR = (arriveHeading + 1) & 3;
        int8_t hB = (arriveHeading + 2) & 3;
        if (hasL) nodes[curNode].openDir[hL] = true;
        if (hasS) nodes[curNode].openDir[hS] = true;
        if (hasR) nodes[curNode].openDir[hR] = true;
        nodes[curNode].openDir[hB] = true;

        if (isEnd) {
            endNode = curNode;
            pushRawStep('E', distMm, arriveHeading);
            return 'E';
        }

        char chosen = 'B';

        if (algoMode == ALGO_LSRB) {
            if      (hasL) chosen = 'L';
            else if (hasS) chosen = 'S';
            else if (hasR) chosen = 'R';
            else           chosen = 'B';
        } else {
            if      (hasL && !nodes[curNode].visitedDir[hL]) chosen = 'L';
            else if (hasS && !nodes[curNode].visitedDir[hS]) chosen = 'S';
            else if (hasR && !nodes[curNode].visitedDir[hR]) chosen = 'R';
            else {
                int8_t bfsDir = findDirToNearestUnvisited(curNode);
                if (bfsDir >= 0) {
                    chosen = deltaToTurn((bfsDir - arriveHeading + 4) & 3);
                } else {
                    if      (hasL) chosen = 'L';
                    else if (hasS) chosen = 'S';
                    else if (hasR) chosen = 'R';
                    else           chosen = 'B';
                }
            }
        }

        pushRawStep(chosen, distMm, arriveHeading);

        int8_t outHeading = (arriveHeading + turnToDelta(chosen)) & 3;
        nodes[curNode].visitedDir[outHeading] = true;
        curHeading = outHeading;
        return chosen;
    }

    // ---------- PATH OPTIMIZATION (BOTH LSRB & DIJKSTRA) ----------
    bool optimizePath(uint8_t algoMode) {
        if (rawCount == 0) return false;

        bool ok = false;
        if (algoMode == ALGO_DIJKSTRA && nodeCount >= 2 && endNode >= 0) {
            ok = optimizeDijkstra();
        }
        if (!ok) {
            ok = optimizeLSRB();
        }

        if (ok) {
            optTotalMm = 0.0f;
            for (uint16_t i = 0; i < optCount; i++) optTotalMm += optPath[i].distMm;
            saveOptimizedToNVS();
        }
        return ok;
    }

    // 1. LSRB Stack Collapse (Preserves exact distances & headings)
    bool optimizeLSRB() {
        optCount = 0;
        for (uint16_t i = 0; i < rawCount; i++) {
            optPath[optCount++] = rawPath[i];

            while (optCount >= 3 &&
                   optPath[optCount - 2].turn == 'B' &&
                   optPath[optCount - 1].turn != 'E') {
                int8_t a   = turnToDelta(optPath[optCount - 3].turn);
                int8_t b   = 2; // 'B' = 180 deg
                int8_t c   = turnToDelta(optPath[optCount - 1].turn);
                int8_t net = (a + b + c) & 3;

                optPath[optCount - 3].turn = deltaToTurn(net);
                optCount -= 2;
            }
        }
        return (optCount > 0);
    }

    // 2. Dijkstra Shortest Path on 2D Coordinate Graph
    bool optimizeDijkstra() {
        if (endNode < 0 || endNode >= (int16_t)nodeCount) return false;

        float   cost[MAX_GRAPH_NODES];
        int16_t parent[MAX_GRAPH_NODES];
        int8_t  parentDir[MAX_GRAPH_NODES];
        bool    done[MAX_GRAPH_NODES];

        for (uint16_t i = 0; i < nodeCount; i++) {
            cost[i]      = 1e9f;
            parent[i]    = -1;
            parentDir[i] = 0;
            done[i]      = false;
        }

        cost[0] = 0.0f;
        parentDir[0] = 0;

        for (uint16_t iter = 0; iter < nodeCount; iter++) {
            int16_t u = -1;
            float best = 1e9f;
            for (uint16_t i = 0; i < nodeCount; i++) {
                if (!done[i] && cost[i] < best) { best = cost[i]; u = (int16_t)i; }
            }
            if (u < 0 || u == endNode) break;
            done[u] = true;

            for (int8_t d = 0; d < 4; d++) {
                int16_t v = nodes[u].nbr[d];
                if (v < 0 || done[v]) continue;
                float turnPen = (u == 0 || d == parentDir[u]) ? 0.0f : DIJKSTRA_TURN_PENALTY;
                float nd = cost[u] + nodes[u].edgeDist[d] + turnPen;
                if (nd < cost[v]) {
                    cost[v]      = nd;
                    parent[v]    = u;
                    parentDir[v] = d;
                }
            }
        }

        if (parent[endNode] < 0) return false;

        int16_t seq[MAX_GRAPH_NODES];
        int16_t len = 0;
        for (int16_t v = endNode; v >= 0 && len < MAX_GRAPH_NODES; v = parent[v]) {
            seq[len++] = v;
        }
        for (int16_t i = 0; i < len / 2; i++) {
            int16_t tmp = seq[i];
            seq[i] = seq[len - 1 - i];
            seq[len - 1 - i] = tmp;
        }
        if (len < 2 || seq[0] != 0) return false;

        optCount = 0;
        for (int16_t i = 0; i < len - 1 && optCount < MAX_PATH_STEPS; i++) {
            int16_t u = seq[i];
            int16_t v = seq[i + 1];

            int8_t dirUV = 0;
            float  distUV = 0.0f;
            for (int8_t d = 0; d < 4; d++) {
                if (nodes[u].nbr[d] == v) { dirUV = d; distUV = nodes[u].edgeDist[d]; break; }
            }

            char turnChar = 'E';
            if (i + 1 < len - 1) {
                int16_t w = seq[i + 2];
                int8_t dirVW = dirUV;
                for (int8_t d = 0; d < 4; d++) {
                    if (nodes[v].nbr[d] == w) { dirVW = d; break; }
                }
                turnChar = deltaToTurn((dirVW - dirUV + 4) & 3);
            }

            optPath[optCount].turn    = turnChar;
            optPath[optCount].heading = dirUV;
            optPath[optCount].distMm  = distUV;
            optPath[optCount].x       = (int16_t)roundf(nodes[v].x);
            optPath[optCount].y       = (int16_t)roundf(nodes[v].y);
            optCount++;
        }
        return (optCount > 0);
    }

    // ---------- NVS FLASH SAVE / LOAD ----------
    void saveOptimizedToNVS() {
        if (optCount == 0) return;
        Preferences p;
        p.begin("projectx_path", false);
        p.putUShort("cnt", optCount);
        p.putBytes("steps", optPath, optCount * sizeof(PathStep));
        p.end();
    }

    bool loadOptimizedFromNVS() {
        Preferences p;
        p.begin("projectx_path", true);
        uint16_t cnt = p.getUShort("cnt", 0);
        if (cnt > 0 && cnt <= MAX_PATH_STEPS) {
            size_t got = p.getBytes("steps", optPath, cnt * sizeof(PathStep));
            p.end();
            if (got == cnt * sizeof(PathStep)) {
                optCount = cnt;
                optTotalMm = 0.0f;
                for (uint16_t i = 0; i < optCount; i++) optTotalMm += optPath[i].distMm;
                return true;
            }
        } else {
            p.end();
        }
        return false;
    }

private:
    void initStartNode() {
        nodeCount = 1;
        nodes[0].x = 0.0f;
        nodes[0].y = 0.0f;
        for (int d = 0; d < 4; d++) {
            nodes[0].nbr[d]        = -1;
            nodes[0].edgeDist[d]   = 0.0f;
            nodes[0].openDir[d]    = (d == 0);
            nodes[0].visitedDir[d] = (d == 0);
        }
    }

    int8_t findDirToNearestUnvisited(int16_t startIdx) {
        int16_t q[MAX_GRAPH_NODES];
        int8_t  firstDir[MAX_GRAPH_NODES];
        bool    vis[MAX_GRAPH_NODES] = {false};
        int     head = 0, tail = 0;

        vis[startIdx] = true;
        for (int8_t d = 0; d < 4; d++) {
            int16_t nb = nodes[startIdx].nbr[d];
            if (nb >= 0 && !vis[nb]) {
                vis[nb]      = true;
                firstDir[nb] = d;
                q[tail++]    = nb;
            }
        }

        while (head < tail) {
            int16_t u = q[head++];
            for (int8_t d = 0; d < 4; d++) {
                if (nodes[u].openDir[d] && !nodes[u].visitedDir[d]) {
                    return firstDir[u];
                }
            }
            for (int8_t d = 0; d < 4; d++) {
                int16_t nb = nodes[u].nbr[d];
                if (nb >= 0 && !vis[nb]) {
                    vis[nb]      = true;
                    firstDir[nb] = firstDir[u];
                    q[tail++]    = nb;
                }
            }
        }
        return -1;
    }
};