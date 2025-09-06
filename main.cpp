#include <GLFW/glfw3.h>
#include <stdio.h>
#include <iostream>
#include <time.h>
#include <thread>
#include <chrono>
#include <cstdlib>
#include <cmath>

using namespace std::this_thread;
using namespace std::chrono;

int delay = 0; // delay in ns for visualisation
int lineWidth = 10;

//mazeCreation
const int size = 80;
bool visited[size * size];
bool walls[size * size][2] = { 0 }; //0 for a wall, 1 for no wall  ( [0] = left, [1] = top )

//mazeSolving
int start = 0; // start position
int goal = size * size - 1; // end position

int path[size * size] = {0}; //path array
int mazeBlocks[size * size][5]; // [0]=g, [1]=h, [2]=f, [3]=explored, [4]=previous (for A*)
int pos = start;
int rot = 0; //0 north, rotating clockwise
int pathIndex = 0;
int emptyWalls[4] = { 0 }; //0 not empty, !0 empty
int emptyWallsCount = 0;

// -------- Maze Creation --------
int nextCell(int pos, int size) {
    int optionCount = 0;
    int options[4];

    // up
    if (pos >= size) { if (visited[pos - size] == 0) { options[optionCount] = -size; optionCount++; } }
    // right
    if ((pos + 1) % size != 0) { if (visited[pos + 1] == 0) { options[optionCount] = 1; optionCount++; } }
    // down
    if (pos < size * (size - 1)) { if (visited[pos + size] == 0) { options[optionCount] = size; optionCount++; } }
    // left
    if (pos % size != 0) { if (visited[pos - 1] == 0) { options[optionCount] = -1; optionCount++; } }

    if (optionCount == 0) return 0;
    return options[std::rand() % optionCount];
}

void connect(int pos1, int pos2) {
    if (pos2 > pos1) {
        if (pos2 == pos1 + 1) {
            walls[pos2][0] = 1; // open left of pos2
        } else {
            walls[pos2][1] = 1; // open top of pos2 (coming from above)
        }
    } else {
        if (pos1 == pos2 + 1) {
            walls[pos1][0] = 1; // open left of pos1
        } else {
            walls[pos1][1] = 1; // open top of pos1
        }
    }
}

void randomdfs(int p, int size) {
    visited[p] = 1;
    int nxt = p + nextCell(p, size);

    while (nxt != p) {
        sleep_for(nanoseconds(delay)); // watch maze creation
        connect(p, nxt);
        p = nxt;
        randomdfs(p, size);
        nxt = p + nextCell(p, size);
    }
}

// -------- Maze Solving (RH + A*) --------
bool move() {
    char dir = '/';

    switch (std::abs(rot) % 4) {
        case 0: dir = 'N'; break;
        case 1: dir = 'E'; break;
        case 2: dir = 'S'; break;
        case 3: dir = 'W'; break;
    }

    switch (dir) {
    case 'E':
        if ((pos + 1) % size != 0 && walls[pos + 1][0] == 1) {
            pos += 1; pathIndex++; path[pos] = pathIndex; return true;
        }
        return false;
    case 'S':
        if (pos < size * (size - 1) && walls[pos + size][1] == 1) {
            pos += size; pathIndex++; path[pos] = pathIndex; return true;
        }
        return false;
    case 'W':
        if (pos % size != 0 && walls[pos][0] == 1) {
            pos -= 1; pathIndex++; path[pos] = pathIndex; return true;
        }
        return false;
    case 'N':
        if (pos >= size && walls[pos][1] == 1) {
            pos -= size; pathIndex++; path[pos] = pathIndex; return true;
        }
        return false;
    default:
        return false;
    }
}

// utility: collect open neighbors
void getEmptyWalls() {
    emptyWallsCount = 0;
    for (int i = 0; i < 4; i++) emptyWalls[i] = 0;

    // north
    if (pos >= size && walls[pos][1]) {
        emptyWalls[emptyWallsCount++] = -size;
    }
    // east
    if ((pos + 1) % size != 0 && walls[pos + 1][0]) {
        emptyWalls[emptyWallsCount++] = 1;
    }
    // south
    if (pos < size * (size - 1) && walls[pos + size][1]) {
        emptyWalls[emptyWallsCount++] = size;
    }
    // west
    if (pos % size != 0 && walls[pos][0]) {
        emptyWalls[emptyWallsCount++] = -1;
    }
}

void aStarCalculate(int position) {
    int g = mazeBlocks[pos][0] + 1;
    int h = std::abs(position % size - goal % size) +
            std::abs((position / size) - (goal / size));
    int f = g + h;

    // FIX: keep better (lower) f
    if (mazeBlocks[position][2] == 0 || mazeBlocks[position][2] > f) {
        mazeBlocks[position][0] = g;
        mazeBlocks[position][1] = h;
        mazeBlocks[position][2] = f;
        mazeBlocks[position][4] = pos; // previous
    }
}

void createMazeDFS() {
    for (int i = 0; i < size * size; i++) visited[i] = 0;
    randomdfs(0, size);
}

void solveMazeRH() {
    path[0] = 1;
    rot = 1; // look south

    while (pos != goal) {
        rot++;
        if (!move()) {
            rot--;
            if (!move()) {
                rot--;
                if (!move()) {
                    rot--;
                    (void)move();
                }
            }
        }
        sleep_for(nanoseconds(delay));
    }
}

void solveMazeAstar() {
    // reset A* state
    for (int i = 0; i < size * size; i++) {
        for (int j = 0; j < 5; j++) mazeBlocks[i][j] = 0;
    }

    mazeBlocks[pos][0] = 0;
    mazeBlocks[pos][1] = std::abs(pos % size - goal % size) +
                         std::abs((pos / size) - (goal / size));
    mazeBlocks[pos][2] = mazeBlocks[pos][1];
    mazeBlocks[pos][3] = 1; // explored

    while (pos != goal) {
        sleep_for(nanoseconds(delay));

        int minf = size * size * 10;
        int minh = size * size * 10;
        int nextPos = start;

        getEmptyWalls();

        // update neighbors
        for (int i = 0; i < emptyWallsCount; i++) {
            int nb = pos + emptyWalls[i];
            if (!mazeBlocks[nb][3]) aStarCalculate(nb);
        }

        // pick global best from open set
        for (int i = 0; i < size * size; i++) {
            if (mazeBlocks[i][3] == 0 && mazeBlocks[i][2] != 0) {
                if (mazeBlocks[i][2] < minf ||
                    (mazeBlocks[i][2] == minf && mazeBlocks[i][1] < minh)) {
                    minf = mazeBlocks[i][2];
                    minh = mazeBlocks[i][1];
                    nextPos = i;
                }
            }
        }

        pos = nextPos;
        mazeBlocks[pos][3] = 1; // mark explored
    }

    // backtrack final path
    while (pos != start) {
        sleep_for(nanoseconds(delay));
        path[pos] = -1;
        pos = mazeBlocks[pos][4];
    }
    path[start] = -1;
    pos = goal; // for rendering
}

// -------- Rendering --------
static void key_cb(GLFWwindow* w, int key, int, int action, int) {
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) {
        glfwSetWindowShouldClose(w, GLFW_TRUE);
    }
}

int draw() {
    if (!glfwInit()) return -1;

    GLFWwindow* window = glfwCreateWindow(1200, 1200, "Maze Solver", NULL, NULL);
    if (!window) { glfwTerminate(); return -1; }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // VSync
    glfwSetKeyCallback(window, key_cb);
    glClearColor(0.95f, 0.95f, 0.95f, 1.0f);

    while (!glfwWindowShouldClose(window)) {
        glClear(GL_COLOR_BUFFER_BIT);
        float gridSize = (float)size;

        for (int j = 0; j < size; j++) {
            for (int i = 0; i < size; i++) {

                int position = i + j * size;
                int cpathIndex = path[position];

                if (position == pos) {
                    glColor3f(0, 1, 0);            // current
                } else if (position == start) {
                    glColor3f(1, 0, 0);            // start
                } else if (cpathIndex == -1) {
                    glColor3f(1, 1, 0.4f);         // A* final path
                } else if (mazeBlocks[position][3] != 0) {
                    glColor3f(0.7f, 1, 0.7f);      // explored
                } else if (mazeBlocks[position][2] != 0) {
                    glColor3f(0.6f, 0.6f, 1);      // in open set
                } else if (cpathIndex > 0) {
                    glColor3f(1, 0.6f, 0.6f);      // RH path
                } else {
                    glColor3f(1, 1, 1);            // untouched
                }

                glBegin(GL_QUADS);
                glVertex2f(-1 + (2 * i) / gridSize,                 1 - (2 * j) / gridSize);
                glVertex2f(-1 + (2 * i) / gridSize + 2 / gridSize,  1 - (2 * j) / gridSize);
                glVertex2f(-1 + (2 * i) / gridSize + 2 / gridSize,  1 - ((2 * j) / gridSize) - 2 / gridSize);
                glVertex2f(-1 + (2 * i) / gridSize,                 1 - ((2 * j) / gridSize) - 2 / gridSize);
                glEnd();

                glColor3f(0, 0, 0);

                // vertical walls (left edge of this cell)
                if (walls[position][0] == 0) {
                    for (int l = 1; l < lineWidth; l++){
                        glBegin(GL_LINES);
                        glVertex2f(-1 + (2 * i) / gridSize + 0.001f * l, 1 - (2 * j) / gridSize);
                        glVertex2f(-1 + (2 * i) / gridSize + 0.001f * l, 1 - ((2 * j) / gridSize) - 2 / gridSize);
                        glEnd();
                    }
                }

                // horizontal walls (top edge of this cell)
                if (walls[position][1] == 0) {
                    for (int l = 1; l < lineWidth; l++){
                        glBegin(GL_LINES);
                        glVertex2f(-1 + (2 * i) / gridSize,                 1 - (2 * j) / gridSize + 0.001f * l);
                        glVertex2f(-1 + (2 * i) / gridSize + 2 / gridSize,  1 - (2 * j) / gridSize + 0.001f * l);
                        glEnd();
                    }
                }
            }
        }

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    glfwTerminate();
    return 0;
}

int main(void)
{
    std::srand((unsigned)time(NULL));

    // red = RH path, yellow = A* final path
    std::thread drawMaze(draw);

    createMazeDFS();

    // Right-hand rule path (visualized in red-ish)
    solveMazeRH();

    // A* path (visualized in yellow)
    pos = start;
    solveMazeAstar();

    drawMaze.join();
    return 0;
}
