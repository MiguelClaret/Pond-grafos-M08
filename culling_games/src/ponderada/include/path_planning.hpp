#pragma once

#include <utility>
#include <vector>

// BFS para grid com 0=livre, 1=parede, 2=alvo, -1=desconhecido.
// Usa ponteiros crus para os nós do caminho (parent).
std::vector<std::pair<int, int>> bfs_plan(int** grid, int width, int height,
                                          int start_r, int start_c,
                                          int goal_r, int goal_c,
                                          bool allow_unknown = false);
