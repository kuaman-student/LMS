#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "Config.h"

class MazeSolver {
public:
    MazeRunMode mode = MAZE_MODE_EXPLORE;
    char rawPath[MAZE_MAX_PATH_LEN] = {0};
    uint16_t rawLen = 0;

    char solvedPath[MAZE_MAX_PATH_LEN] = {0};
    uint16_t solvedLen = 0;
    uint16_t replayIdx = 0;

    void clear(bool clearFlash = false) {
        rawLen = 0;
        solvedLen = 0;
        replayIdx = 0;
        rawPath[0] = '\0';
        solvedPath[0] = '\0';
        if (clearFlash) {
            Preferences p;
            p.begin("maze_lsrb", false);
            p.clear();
            p.end();
        }
    }

    void setMode(MazeRunMode m) {
        mode = m;
        replayIdx = 0;
    }

    // Record a turn or dead-end move ('L', 'S', 'R', 'B') and simplify backtracks
    void recordMove(char moveChar) {
        if (moveChar != 'L' && moveChar != 'S' && moveChar != 'R' && moveChar != 'B') return;
        if (rawLen + 1 >= MAZE_MAX_PATH_LEN) return;

        rawPath[rawLen++] = moveChar;
        rawPath[rawLen] = '\0';
        simplify();
    }

    // Standard LSRB reduction: replace X-B-Y using (deg(X) + 180 + deg(Y)) % 360
    // where L = 270, S = 0, R = 90, B = 180
    void simplify() {
        solvedLen = 0;
        for (uint16_t i = 0; i < rawLen; i++) {
            solvedPath[solvedLen++] = rawPath[i];
            solvedPath[solvedLen] = '\0';

            while (solvedLen >= 3 && solvedPath[solvedLen - 2] == 'B') {
                char x = solvedPath[solvedLen - 3];
                char y = solvedPath[solvedLen - 1];
                int degX = moveToDeg(x);
                int degY = moveToDeg(y);
                if (degX < 0 || degY < 0) break;

                int combDeg = (degX + 180 + degY) % 360;
                char reduced = degToMove(combDeg);
                solvedLen -= 3;
                solvedPath[solvedLen++] = reduced;
                solvedPath[solvedLen] = '\0';
            }
        }
    }

    // Choose next move ('L', 'S', 'R', 'B', 'E') for current junction state
    char chooseNextMove(bool hasLeft, bool hasStraight, bool hasRight, bool isFinish) {
        if (isFinish) return 'E';

        // Only decision points are recorded, so only they may consume a replay step
        int options = (int)hasLeft + (int)hasStraight + (int)hasRight;
        if (mode == MAZE_MODE_REPLAY && options >= 2 && replayIdx < solvedLen) {
            char planned = solvedPath[replayIdx++];
            if (planned == 'L' && hasLeft)     return 'L';
            if (planned == 'S' && hasStraight) return 'S';
            if (planned == 'R' && hasRight)    return 'R';
            // Fallback to LSRB if physical branch differs from planned replay step
        }

        if (hasLeft)     return 'L';
        if (hasStraight) return 'S';
        if (hasRight)    return 'R';
        return 'B';
    }

    void saveSolvedToNVS() {
        simplify();
        Preferences p;
        p.begin("maze_lsrb", false);
        p.putString("solved", solvedPath);
        p.putUShort("slen", solvedLen);
        p.end();
    }

    void loadSolvedFromNVS() {
        Preferences p;
        p.begin("maze_lsrb", true);
        String s = p.getString("solved", "");
        uint16_t n = p.getUShort("slen", 0);
        p.end();

        if (n > 0 && n < MAZE_MAX_PATH_LEN) {
            strncpy(solvedPath, s.c_str(), MAZE_MAX_PATH_LEN - 1);
            solvedPath[MAZE_MAX_PATH_LEN - 1] = '\0';
            solvedLen = (uint16_t)strlen(solvedPath);
        } else {
            solvedLen = 0;
            solvedPath[0] = '\0';
        }
        replayIdx = 0;
    }

private:
    static int moveToDeg(char m) {
        switch (m) {
            case 'L': return 270;
            case 'S': return 0;
            case 'R': return 90;
            case 'B': return 180;
            default:  return -1;
        }
    }

    static char degToMove(int deg) {
        int norm = ((deg % 360) + 360) % 360;
        switch (norm) {
            case 270: return 'L';
            case 0:   return 'S';
            case 90:  return 'R';
            case 180: return 'B';
            default:  return 'S';
        }
    }
};