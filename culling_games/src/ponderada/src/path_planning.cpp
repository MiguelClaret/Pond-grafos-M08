#include "path_planning.hpp"

#include <algorithm>
#include <queue>
#include <vector>

// estrutura para representar um nó na busca BFS
struct PathBfsNode {
  int r;
  int c;
  PathBfsNode* parent;
};

// função para executar o algoritmo BFS e encontrar o caminho
std::vector<std::pair<int, int>> bfs_plan(int** grid, int width, int height,
                                          int start_r, int start_c,
                                          int goal_r, int goal_c,
                                          bool allow_unknown) {
  // matriz para rastrear células visitadas                                            
  std::vector<std::vector<bool>> visited(height, std::vector<bool>(width, false));
  // fila para a fronteira da busca BFS
  std::queue<PathBfsNode*> frontier;
  // vetor para armazenar nós alocados dinamicamente
  std::vector<PathBfsNode*> allocated;

  // função lambda para verificar se uma célula é livre para movimento
  auto is_free = [&](int r, int c) {
    // verifica limites do grid
    if (r < 0 || c < 0 || r >= height || c >= width) return false;
    int cell = grid[r][c];
    if (cell == 1) return false; 
    // permite células desconhecidas se allow_unknown for verdadeiro
    if (cell == -1 && !allow_unknown) return false;
    return true;
  };

  // inicializa a busca BFS
  PathBfsNode* start = new PathBfsNode{start_r, start_c, nullptr};
  // marca a célula inicial como visitada
  visited[start_r][start_c] = true;
  // adiciona o nó inicial à fronteira
  frontier.push(start);
  // armazena o nó alocado
  allocated.push_back(start);

  // nó que representa o objetivo quando encontrado
  PathBfsNode* goal = nullptr;
  // movimentos possíveis: cima, baixo, esquerda, direita
  const int dr[4] = {-1, 1, 0, 0};
  const int dc[4] = {0, 0, -1, 1};

  // loop principal da busca BFS
  while (!frontier.empty()) {
    // remove o nó da frente da fila
    PathBfsNode* cur = frontier.front();
    frontier.pop();
    // verifica se o nó atual é o objetivo
    if (cur->r == goal_r && cur->c == goal_c) {
      goal = cur;
      break;
    }
    // explora os vizinhos do nó atual
    for (int i = 0; i < 4; ++i) {
      int nr = cur->r + dr[i];
      int nc = cur->c + dc[i];
      // verifica se o vizinho é válido e não visitado
      if (nr < 0 || nc < 0 || nr >= height || nc >= width) continue;
      if (!visited[nr][nc] && is_free(nr, nc)) {
        PathBfsNode* nxt = new PathBfsNode{nr, nc, cur};
        visited[nr][nc] = true;
        frontier.push(nxt);
        allocated.push_back(nxt);
      }
    }
  }
  // reconstrói o caminho do objetivo até o início
  std::vector<std::pair<int, int>> path;
  if (goal) {
    for (PathBfsNode* p = goal; p != nullptr; p = p->parent) {
      path.emplace_back(p->r, p->c);
    }
    std::reverse(path.begin(), path.end());
  }
  // libera a memória alocada para os nós
  for (PathBfsNode* n : allocated) {
    delete n;
  }
  return path;
}
