#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// ROS2 interfaces
#include "cg_interfaces/srv/get_map.hpp"
#include "cg_interfaces/srv/move_cmd.hpp"

// implementação do BFS
#include "path_planning.hpp"

// ROS2
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

// classe que herda de rclcpp::Node, encapsula toda a logica do desafio 1
class Desafio1Node : public rclcpp::Node {
public:
  // construtor do nó
  Desafio1Node()
      : rclcpp::Node("cg_desafio1") {
    // cria os clientes para os servicos /get_map e /move_command
    map_client_ = create_client<cg_interfaces::srv::GetMap>("/get_map");
    move_client_ = create_client<cg_interfaces::srv::MoveCmd>("/move_command");
  }
  
  // função principal de iniciar tudo
  void run() {
    // chama função para pegar o mapa
    auto map_resp = pega_mapa();
    if (!map_resp) {
      RCLCPP_ERROR(get_logger(), "Nao foi possivel obter mapa.");
      return;
    }
    // chama função para processar o mapa, passando o "map_resp" em referência, só permitindo a leitura
    if (!processa_mapa(*map_resp)) {
      RCLCPP_ERROR(get_logger(), "Falha ao processar mapa.");
      return;
    }
    // Executa o caminho encontrado
    executa_caminho();
  }

private:
  // Clientes para os servicos, em SharedPtr para gerenciar o ciclo de vida
  rclcpp::Client<cg_interfaces::srv::GetMap>::SharedPtr map_client_;
  rclcpp::Client<cg_interfaces::srv::MoveCmd>::SharedPtr move_client_;

  // Dimensões do mapa e posições
  int rows_{0};
  int cols_{0};
  int sr_{-1};
  int sc_{-1};
  int tr_{-1};
  int tc_{-1};
  // Representação do mapa e caminho
  std::vector<std::vector<int>> grid_int_;
  std::vector<std::pair<int, int>> path_;

  // Função para chamar o serviço /get_map e obter o mapa
  // Que retorna um ponteiro compartilhado para a resposta do serviço
  std::shared_ptr<cg_interfaces::srv::GetMap::Response> pega_mapa() {
    // Usamos um executor para aguardar a resposta do serviço
    rclcpp::executors::SingleThreadedExecutor exec;
    // Adiciona o nó ao executor
    exec.add_node(shared_from_this());

    for (int i = 0; i < 30; ++i) {
      if (map_client_->wait_for_service(1s)) break;
      RCLCPP_WARN(get_logger(), "Aguardando /get_map... tent %d/30", i + 1);
    }
    if (!map_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Servico /get_map indisponivel.");
      return nullptr;
    }

    // Cria a requisição para enviar ao serviço
    auto req = std::make_shared<cg_interfaces::srv::GetMap::Request>();
    // Envia a requisição de forma assíncrona
    auto future = map_client_->async_send_request(req);
    // Aguarda a resposta com timeout de 30 segundos
    auto status = exec.spin_until_future_complete(future, 30s);
    if (status != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Timeout ao chamar /get_map.");
      return nullptr;
    }
    // Retorna a resposta obtida
    return future.get();
  }
  
  // Função para processar o mapa obtido
  bool processa_mapa(const cg_interfaces::srv::GetMap::Response &resp) {
    // Converte os dados do mapa do formato recebido para uma matriz 2D
    // Cria referencias constantes para facilitar o acesso
    const auto &flat = resp.occupancy_grid_flattened;
    const auto &shape = resp.occupancy_grid_shape;
    if (shape.size() != 2) {
      RCLCPP_ERROR(get_logger(), "Shape do mapa invalido.");
      return false;
    }
    rows_ = shape[0];
    cols_ = shape[1];
    if (rows_ * cols_ != static_cast<int>(flat.size())) {
      RCLCPP_ERROR(get_logger(), "Tamanho do mapa nao bate com shape.");
      return false;
    }

    // Reconstrói a grade 2D de strings
    std::vector<std::vector<std::string>> grid(rows_, std::vector<std::string>(cols_));
    int idx = 0;
    for (int r = 0; r < rows_; ++r) {
      for (int c = 0; c < cols_; ++c) {
        grid[r][c] = flat[idx++];
      }
    }

    // Encontra as posições de 'r' e 't' e converte a grade para int
    sr_ = sc_ = tr_ = tc_ = -1;
    for (int r = 0; r < rows_; ++r) {
      for (int c = 0; c < cols_; ++c) {
        if (grid[r][c] == "r") {
          sr_ = r;
          sc_ = c;
        } else if (grid[r][c] == "t") {
          tr_ = r;
          tc_ = c;
        }
      }
    }
    // Verifica se encontrou as posições de 'r' e 't'
    if (sr_ == -1 || tr_ == -1) {
      RCLCPP_ERROR(get_logger(), "Mapa sem r ou t.");
      return false;
    }

    // Converte a grade para representação inteira
    grid_int_.assign(rows_, std::vector<int>(cols_, 0));
    // Mapeamento: 'b' -> 1: parede; 't' -> 2: target; outros -> 0: livre
    for (int r = 0; r < rows_; ++r) {
      for (int c = 0; c < cols_; ++c) {
        char ch = grid[r][c].empty() ? 'f' : grid[r][c][0];
        if (ch == 'b') grid_int_[r][c] = 1;
        else if (ch == 't') grid_int_[r][c] = 2;
        else grid_int_[r][c] = 0;
      }
    }

    // Converte para int** temporário para chamar bfs_plan.
    int **grid_ptr = new int *[rows_];
    // Preenche grid_ptr com os dados de grid_int_
    for (int r = 0; r < rows_; ++r) {
      grid_ptr[r] = new int[cols_];
      for (int c = 0; c < cols_; ++c) grid_ptr[r][c] = grid_int_[r][c];
    }
    // Chama o planejador BFS para encontrar o caminho
    path_ = bfs_plan(grid_ptr, cols_, rows_, sr_, sc_, tr_, tc_, false);

    // Libera a memória alocada para grid_ptr
    for (int r = 0; r < rows_; ++r) delete[] grid_ptr[r];
    delete[] grid_ptr;

    // Verifica se um caminho foi encontrado
    if (path_.empty()) {
      RCLCPP_ERROR(get_logger(), "Nao ha caminho de r ate t.");
      return false;
    }

    RCLCPP_INFO(get_logger(), "Caminho encontrado com %zu passos.", path_.size() - 1);
    return true;
  }

  // Função para mover o robô em uma direção específica
  bool movimenta_robo(const std::string &dir) {
    // Usamos um executor para aguardar a resposta do serviço
    rclcpp::executors::SingleThreadedExecutor exec;
    // Adiciona o nó ao executor
    exec.add_node(shared_from_this());

    for (int i = 0; i < 30; ++i) {
      if (move_client_->wait_for_service(1s)) break;
      RCLCPP_WARN(get_logger(), "Aguardando /move_command... tent %d/30", i + 1);
    }
    if (!move_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Servico /move_command indisponivel.");
      return false;
    }

    // Cria a requisição para enviar ao serviço
    auto req = std::make_shared<cg_interfaces::srv::MoveCmd::Request>();
    // Define a direção do movimento
    req->direction = dir;
    auto future = move_client_->async_send_request(req);
    // Aguarda a resposta com timeout de 10 segundos
    auto status = exec.spin_until_future_complete(future, 10s);
    //verifica se houve timeout
    if (status != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Timeout ao chamar /move_command.");
      return false;
    }
    // Obtém a resposta
    auto resp = future.get();
    if (!resp->success) {
      RCLCPP_WARN(get_logger(), "Movimento %s falhou.", dir.c_str());
    }
    // Retorna se o movimento foi bem-sucedido
    return resp->success;
  }

  // Função para executar o caminho encontrado
  void executa_caminho() {
    // Itera sobre o caminho e move o robô passo a passo
    for (size_t i = 1; i < path_.size(); ++i) {
      // Obtém a posição anterior e a atual
      auto [pr, pc] = path_[i - 1];
      auto [cr, cc] = path_[i];
      // Determina a direção do movimento
      std::string dir;
      // Compara as posições para definir a direção
      if (cr == pr - 1 && cc == pc) dir = "up";
      else if (cr == pr + 1 && cc == pc) dir = "down";
      else if (cr == pr && cc == pc - 1) dir = "left";
      else if (cr == pr && cc == pc + 1) dir = "right";
      else {
        RCLCPP_ERROR(get_logger(), "Passo invalido na reconstrução.");
        break;
      }
      if (!movimenta_robo(dir)) {
        RCLCPP_ERROR(get_logger(), "Falhou em mover para %s.", dir.c_str());
        break;
      }
      // delay entre os movimentos
      std::this_thread::sleep_for(50ms);
    }
  }
};

int main(int argc, char **argv) {
  // Inicializa o ROS2
  rclcpp::init(argc, argv);
  // Cria o nó e executa a lógica do desafio 1
  auto node = std::make_shared<Desafio1Node>();
  node->run();
  // Encerra o ROS2
  rclcpp::shutdown();
  return 0;
}
