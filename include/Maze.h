// Maze.h
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "Config.h"

class MazeSolver {
public:
    MazeRunMode mode = MAZE_MODE_EXPLORE;

    char     rawPath[MAZE_MAX_PATH_LEN]    = {0};
    uint16_t rawLen                        = 0;

    char     solvedPath[MAZE_MAX_PATH_LEN] = {0};
    uint16_t solvedLen                     = 0;
    uint16_t replayIdx                     = 0;

    void clear(bool clearFlash = false) {
        rawLen        = 0;
        solvedLen     = 0;
        replayIdx     = 0;
        rawPath[0]    = '\0';
        solvedPath[0] = '\0';

        if (clearFlash) {
            Preferences p;
            p.begin("maze_lsrb", false);
            p.clear();
            p.end();
        }
    }

    void setMode(MazeRunMode m) {
        mode      = m;
        replayIdx = 0;
    }

    // Record a move ('L', 'S', 'R', 'B') and simplify backtracks immediately
    void recordMove(char moveChar) {
        if (moveChar != 'L' && moveChar != 'S' && moveChar != 'R' && moveChar != 'B') return;
        if (rawLen + 1 >= MAZE_MAX_PATH_LEN) return;

        rawPath[rawLen++] = moveChar;
        rawPath[rawLen]   = '\0';
        simplify();
    }

    // Standard LSRB reduction:
    // Combine (prevTurn -> 180 deg back 'B' -> nextTurn) into net heading change:
    //   L = -90 deg (270), S = 0 deg, R = +90 deg (90), B = 180 deg
    //   netDeg = (deg(X) + 180 + deg(Y)) % 360
    // Examples:
    //   L B R -> (270 + 180 + 90) % 360 = 180 -> B
    //   L B S -> (270 + 180 + 0)  % 360 = 90  -> R
    //   L B L -> (270 + 180 + 270)% 360 = 0   -> S
    //   R B L -> (90  + 180 + 270)% 360 = 180 -> B
    //   S B L -> (0   + 180 + 270)% 360 = 90  -> R
    //   S B S -> (0   + 180 + 0)  % 360 = 180 -> B
    void simplify() {
        solvedLen     = 0;
        solvedPath[0] = '\0';

        for (uint16_t i = 0; i < rawLen; i++) {
            solvedPath[solvedLen++] = rawPath[i];
            solvedPath[solvedLen]   = '\0';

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
                solvedPath[solvedLen]   = '\0';
            }
        }
    }

    // Choose next move ('L', 'S', 'R', 'B', 'E') for current junction state.
    // Returns 'L', 'S', 'R', 'B', or 'E' (Finish).
    char chooseNextMove(bool hasLeft, bool hasStraight, bool hasRight, bool isFinish) {
        if (isFinish) return 'E';

        int branchCount = (hasLeft ? 1 : 0) + (hasStraight ? 1 : 0) + (hasRight ? 1 : 0);

        // In Replay mode, consume a planned step at decision junctions (2+ options).
        // If the planned branch isn't present physically, fall back to standard LSRB.
        if (mode == MAZE_MODE_REPLAY && branchCount >= 2 && replayIdx < solvedLen) {
            char planned = solvedPath[replayIdx++];
            if (planned == 'L' && hasLeft)     return 'L';
            if (planned == 'S' && hasStraight) return 'S';
            if (planned == 'R' && hasRight)    return 'R';
        }

        // Standard LSRB priority: Left -> Straight -> Right -> Back (180)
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
        String s   = p.getString("solved", "");
        uint16_t n = p.getUShort("slen", 0);
        p.end();

        if (n > 0 && n < MAZE_MAX_PATH_LEN) {
            strncpy(solvedPath, s.c_str(), MAZE_MAX_PATH_LEN - 1);
            solvedPath[MAZE_MAX_PATH_LEN - 1] = '\0';
            solvedLen = (uint16_t)strlen(solvedPath);
        } else {
            solvedLen     = 0;
            solvedPath[0] = '\0';
        }
        replayIdx = 0;
    }

private:
    static int moveToDeg(char m) {
        switch (m) {
            case 'L': return 270; // -90 deg
            case 'S': return 0;   // 0 deg
            case 'R': return 90;  // +90 deg
            case 'B': return 180; // 180 deg back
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