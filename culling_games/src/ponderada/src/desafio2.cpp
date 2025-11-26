#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// inclui mensagens e serviços necessários.
#include "cg_interfaces/msg/robot_sensors.hpp"
#include "cg_interfaces/srv/move_cmd.hpp"
#include "cg_interfaces/srv/reset.hpp"
#include "path_planning.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

// valores usados no grid interno.
constexpr int UNKNOWN = -1;
constexpr int FREE = 0;
constexpr int WALL = 1;
constexpr int TARGET = 2;

// nó responsável por mapear o ambiente apenas com os sensores locais e depois planejar o caminho usando o BFS já existente.
class Desafio2 : public rclcpp::Node {
public:
  // construtor do nó.
  Desafio2()
      : rclcpp::Node("cg_desafio2"),
        grid_(GRID_SIZE, std::vector<int>(GRID_SIZE, UNKNOWN)),
        visited_exploration_(GRID_SIZE, std::vector<bool>(GRID_SIZE, false)),
        cur_r_(GRID_SIZE / 2),
        cur_c_(GRID_SIZE / 2),
        start_r_(GRID_SIZE / 2),
        start_c_(GRID_SIZE / 2),
        goal_r_(-1),
        goal_c_(-1),
        target_found_(false),
        sensors_ready_(false) {
    // posição inicial do e começa como livre.
    grid_[cur_r_][cur_c_] = FREE;
    visited_exploration_[cur_r_][cur_c_] = true;
    
    // inscreve no tópico de sensores.
    sensors_sub_ = create_subscription<cg_interfaces::msg::RobotSensors>(
        "/culling_games/robot_sensors", 10,
        std::bind(&Desafio2::sensorCallback, this, std::placeholders::_1));

    // cria clientes para os serviços de movimento e reset.
    move_client_ = create_client<cg_interfaces::srv::MoveCmd>("/move_command");
    reset_client_ = create_client<cg_interfaces::srv::Reset>("/reset");
  }

  // função principal do nó: espera sensores, explora e depois planeja o caminho.
  void run() {
    // espera a primeira leitura de sensores.
    esperaPrimeiroSensor();
    // exploração do ambiente.
    explorar();
    if (target_found_) {
      RCLCPP_INFO(get_logger(),
                  "Mapeamento concluido. Alvo detectado em (%d,%d).",
                  goal_r_, goal_c_);
    } else {
      RCLCPP_INFO(get_logger(), "Mapeamento concluido. Alvo NAO detectado.");
    }

    if (!target_found_) {
      RCLCPP_WARN(get_logger(),
                  "Exploracao terminou sem encontrar o alvo. Nada a executar.");
      return;
    }

    // pequena contagem antes de reiniciar e executar o caminho.
    RCLCPP_INFO(get_logger(), "Mapa completo. Iniciando contagem de 5 segundos antes do reset.");
    for (int i = 5; i >= 1; --i) {
      RCLCPP_INFO(get_logger(), "Reset em %d...", i);
      std::this_thread::sleep_for(1s);
    }
    // chama o serviço de reset para reposicionar o robô.
    if (!reset_map()) {
      RCLCPP_ERROR(get_logger(), "Reset do mapa falhou. Abandonando execucao.");
      return;
    }

    // espera sensores refletirem o novo estado após reset.
    int before_reset_seq = sensor_seq_;
    esperaUpdateSensor(before_reset_seq, 2000);
    std::this_thread::sleep_for(200ms);
    // após reset robô volta para posicao inicial lógica.
    cur_r_ = start_r_;
    cur_c_ = start_c_;
    // reinicia estrutura de visitados para o planejamento final.
    visited_exploration_.assign(GRID_SIZE, std::vector<bool>(GRID_SIZE, false));
    // planeja e executa o menor caminho até o alvo.
    planAndExecutePath();
  }

private:
  static constexpr int GRID_SIZE = 100;  // grade quadrada suficientemente grande

  // assinatura da subscrição dos sensores.
  rclcpp::Subscription<cg_interfaces::msg::RobotSensors>::SharedPtr sensors_sub_;
  // clientes para os serviços.
  rclcpp::Client<cg_interfaces::srv::MoveCmd>::SharedPtr move_client_;
  rclcpp::Client<cg_interfaces::srv::Reset>::SharedPtr reset_client_;

  // mapa interno
  std::vector<std::vector<int>> grid_;       
   // posições já visitadas pelo robô           
  std::vector<std::vector<bool>> visited_exploration_; 
  int cur_r_;
  int cur_c_;
  int start_r_;
  int start_c_;
  int goal_r_;
  int goal_c_;
  bool target_found_;
  bool sensors_ready_;
  int sensor_seq_{0};              
  int last_move_sensor_seq_{0};    

  // aguarda a primeira leitura de sensores para ter informação local mínima.
  void esperaPrimeiroSensor() {
    // aguarda até receber a primeira mensagem de sensores.
    while (rclcpp::ok() && !sensors_ready_) {
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(50ms);
    }
    RCLCPP_INFO(get_logger(), "Primeira leitura de sensores recebida.");
  }

  // aguarda uma nova leitura de sensores após mover/resetar.
  void esperaUpdateSensor(int prev_seq, int max_ms = 1000) {
    int waited = 0;
    while (rclcpp::ok() && sensor_seq_ <= prev_seq && waited < max_ms) {
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(20ms);
      waited += 20;
    }
  }

  // atualiza o grid interno com base nos sensores locais.
  void sensorCallback(const cg_interfaces::msg::RobotSensors::SharedPtr msg) {
    // marca que os sensores já estão prontos.
    sensors_ready_ = true;
    // incrementa a sequência de sensores para controle de atualizações.
    ++sensor_seq_;
    // sempre mantém a célula atual como livre.
    grid_[cur_r_][cur_c_] = FREE;

    // função lambda para marcar células com base na leitura do sensor.
    auto marca = [&](int r, int c, const std::string &val) {
      // verifica limites do grid.
      if (r < 0 || c < 0 || r >= GRID_SIZE || c >= GRID_SIZE) return;
      // atualiza a célula conforme o valor do sensor.
      int old = grid_[r][c];
      // interpreta pelo primeiro caractere
      char ch = val.empty() ? 'f' : val[0];  
      // 'B' = parede, 'T' = alvo, 'F'/'R' = livre
      if (ch == 'b' || ch == 'B') {
        grid_[r][c] = WALL;  // nunca atravessa parede
      } else if (ch == 't' || ch == 'T') {
        grid_[r][c] = TARGET;
        goal_r_ = r;
        goal_c_ = c;
        target_found_ = true;
        // não entrar no alvo durante o mapeamento; marca como visitado.
        visited_exploration_[r][c] = true;
      } else if (ch == 'f' || ch == 'F' || ch == 'r' || ch == 'R') {
        if (old != WALL) grid_[r][c] = FREE;  // não sobrescreve parede conhecida
      } else {
        // qualquer outro valor é tratado como livre (fallback), exceto se já era parede.
        if (old != WALL) grid_[r][c] = FREE;
      }
    };

    // marca as células vizinhas conforme os sensores.
    marca(cur_r_ - 1, cur_c_, msg->up);
    marca(cur_r_ + 1, cur_c_, msg->down);
    marca(cur_r_, cur_c_ - 1, msg->left);
    marca(cur_r_, cur_c_ + 1, msg->right);
    // inclui diagonais para detectar alvo antecipadamente.
    marca(cur_r_ - 1, cur_c_ - 1, msg->up_left);
    marca(cur_r_ - 1, cur_c_ + 1, msg->up_right);
    marca(cur_r_ + 1, cur_c_ - 1, msg->down_left);
    marca(cur_r_ + 1, cur_c_ + 1, msg->down_right);

  }

  // envia comando de movimento e aguarda resposta do serviço /move_command.
  bool movimenta_robo(const std::string &dir) {
    // configura executor para aguardar resposta.
    rclcpp::executors::SingleThreadedExecutor exec;
    // adiciona o nó ao executor.
    exec.add_node(shared_from_this());

    for (int i = 0; i < 30; ++i) {
      if (move_client_->wait_for_service(1s)) break;
      RCLCPP_WARN(get_logger(), "Aguardando /move_command... tent %d/30", i + 1);
    }
    if (!move_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Servico /move_command indisponivel.");
      return false;
    }
    // prepara a requisição de movimento.
    auto req = std::make_shared<cg_interfaces::srv::MoveCmd::Request>();
    // define a direção do movimento
    req->direction = dir;
    // envia a requisição de forma assíncrona.
    auto future = move_client_->async_send_request(req);
    // aguarda a resposta com timeout.
    auto status = exec.spin_until_future_complete(future, 10s);
    if (status != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Timeout ao chamar /move_command.");
      return false;
    }
    // pega a resposta e verifica o sucesso.
    auto resp = future.get();
    if (!resp->success) {
      RCLCPP_WARN(get_logger(), "Movimento %s falhou.", dir.c_str());
    }
    return resp->success;
  }

  // loop de exploração anda pelas células livres ainda não visitadas até esgotar vizinhos.
  void explorar() {
    RCLCPP_INFO(get_logger(), "Iniciando exploracao com DFS incremental.");
    // pilha para backtracking.
    std::vector<std::pair<int, int>> stack;
    // inicia na posição atual
    stack.emplace_back(cur_r_, cur_c_);

    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    const std::string dirs[4] = {"up", "down", "left", "right"};

    // loop principal de exploração.
    while (rclcpp::ok()) {
      // processa callbacks para atualizar sensores.
      rclcpp::spin_some(shared_from_this());
      // tenta mover para um vizinho não visitado.
      bool moved = false;
      // verifica os 4 vizinhos.
      for (int i = 0; i < 4; ++i) {
        int nr = cur_r_ + dr[i];
        int nc = cur_c_ + dc[i];
        if (nr < 0 || nc < 0 || nr >= GRID_SIZE || nc >= GRID_SIZE) continue;
        // anda para qualquer célula não marcada como parede/target e não visitada.
        if (grid_[nr][nc] != WALL && grid_[nr][nc] != TARGET &&
            !visited_exploration_[nr][nc]) {
          // tenta mover para a célula.
          int before = sensor_seq_;
          // se mover com sucesso, atualiza posição e marca visitado.
          if (movimenta_robo(dirs[i])) {
            cur_r_ = nr;
            cur_c_ = nc;
            visited_exploration_[cur_r_][cur_c_] = true;
            stack.emplace_back(cur_r_, cur_c_);
            // garante leitura nova antes da próxima decisão
            esperaUpdateSensor(before);  
            // tempo para próxima leitura de sensores
            std::this_thread::sleep_for(50ms); 
            moved = true;
            break;
          }
          // se falhou, marca como visitado para não tentar infinitamente.
          visited_exploration_[nr][nc] = true;
        }
      }
      // se moveu, reinicia o loop para explorar a partir da nova posição. 
      if (moved) continue;

      // nenhum vizinho novo imediato checa se ainda resta algo a explorar em qualquer célula visitada.
      auto existe_frente = [&]() {
        // varre todas as células visitadas
        for (int r = 0; r < GRID_SIZE; ++r) {
          for (int c = 0; c < GRID_SIZE; ++c) {
            if (!visited_exploration_[r][c]) continue;
            const int drn[4] = {-1, 1, 0, 0};
            const int dcn[4] = {0, 0, -1, 1};
            for (int k = 0; k < 4; ++k) {
              int nr = r + drn[k];
              int nc = c + dcn[k];
              if (nr < 0 || nc < 0 || nr >= GRID_SIZE || nc >= GRID_SIZE) continue;
              if (grid_[nr][nc] != WALL && grid_[nr][nc] != TARGET &&
                  !visited_exploration_[nr][nc]) {
                return true;  // encontrou célula livre não visitada
              }
            }
          }
        }
        return false;
      };
      // se não há mais para explorar, termina.
      if (!existe_frente() || stack.size() <= 1) {
        RCLCPP_INFO(get_logger(), "Nenhum vizinho novo e pilha vazia. Exploracao completa.");
        break;
      }
      // backtracking: volta para a última posição na pilha.
      auto prev = stack[stack.size() - 2];
      int pr = prev.first;
      int pc = prev.second;
      // determina a direção de volta
      std::string dir;
      if (pr == cur_r_ - 1 && pc == cur_c_) dir = "up";
      else if (pr == cur_r_ + 1 && pc == cur_c_) dir = "down";
      else if (pr == cur_r_ && pc == cur_c_ - 1) dir = "left";
      else if (pr == cur_r_ && pc == cur_c_ + 1) dir = "right";
      else {
        RCLCPP_ERROR(get_logger(), "Backtracking inconsistente.");
        break;
      }
      // tenta mover de volta.
      if (movimenta_robo(dir)) {
        cur_r_ = pr;
        cur_c_ = pc;
        stack.pop_back();
        esperaUpdateSensor(sensor_seq_);
        std::this_thread::sleep_for(50ms);
      } else {
        RCLCPP_WARN(get_logger(), "Falha ao retroceder para continuar exploracao.");
        break;
      }
    }
  }

  // chama o serviço de reset para reposicionar o robô na origem e manter o grid mapeado.
  bool reset_map() {
    // configura executor para aguardar resposta.
    rclcpp::executors::SingleThreadedExecutor exec;
    // adiciona o nó ao executor.
    exec.add_node(shared_from_this());

    for (int i = 0; i < 30; ++i) {
      if (reset_client_->wait_for_service(1s)) break;
      RCLCPP_WARN(get_logger(), "Aguardando /reset... tent %d/30", i + 1);
    }
    if (!reset_client_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "Servico /reset indisponivel.");
      return false;
    }
    // prepara a requisição de reset.
    auto req = std::make_shared<cg_interfaces::srv::Reset::Request>();
    // define para resetar sem mapa aleatório.
    req->is_random = false;
    // envia a requisição de forma assíncrona.
    auto future = reset_client_->async_send_request(req);
    // aguarda a resposta com timeout.
    auto status = exec.spin_until_future_complete(future, 10s);
    if (status != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Timeout ao chamar /reset.");
      return false;
    }
    RCLCPP_INFO(get_logger(), "Reset concluido, pronto para executar menor caminho.");
    return true;
  }

  // converte o grid para int** e chama o BFS para planejar e executar o caminho final.
  void planAndExecutePath() {
    // verifica se há coordenadas de alvo registradas.
    if (goal_r_ == -1 || goal_c_ == -1) {
      RCLCPP_ERROR(get_logger(), "Nao ha coordenadas de alvo registradas.");
      return;
    }

    // aloca grid esperado pelo bfs_plan.
    int **grid_ptr = new int *[GRID_SIZE];
    // copia o grid interno para o formato necessário.
    for (int r = 0; r < GRID_SIZE; ++r) {
      grid_ptr[r] = new int[GRID_SIZE];
      for (int c = 0; c < GRID_SIZE; ++c) {
        grid_ptr[r][c] = grid_[r][c];
      }
    }

    // usa a posição atual do robô como origem para o caminho final.
    int goal_cell = grid_[goal_r_][goal_c_];
    if (goal_cell == WALL) {
      RCLCPP_ERROR(get_logger(), "Celula do alvo marcada como parede. Abandonando.");
      for (int r = 0; r < GRID_SIZE; ++r) delete[] grid_ptr[r];
      delete[] grid_ptr;
      return;
    }
    // tentativa padrão sem atravessar desconhecidos.
    auto path = bfs_plan(grid_ptr, GRID_SIZE, GRID_SIZE, cur_r_, cur_c_, goal_r_, goal_c_, false);

    if (path.empty()) {
      RCLCPP_WARN(get_logger(), "BFS sem unknown falhou. Tentando permitir unknown.");
      path = bfs_plan(grid_ptr, GRID_SIZE, GRID_SIZE, cur_r_, cur_c_, goal_r_, goal_c_, true);
    }

    // libera o grid alocado.
    for (int r = 0; r < GRID_SIZE; ++r) delete[] grid_ptr[r];
    delete[] grid_ptr;

    if (path.empty()) {
      RCLCPP_ERROR(get_logger(), "BFS nao encontrou caminho ate o alvo.");
      return;
    }

    // executa o caminho planejado.
    RCLCPP_INFO(get_logger(), "Menor caminho tem %zu passos. Executando percurso.",
                path.size() - 1);
    // itera pelos passos do caminho.
    for (size_t i = 1; i < path.size(); ++i) {
      auto [pr, pc] = path[i - 1];
      auto [cr, cc] = path[i];
      std::string dir;
      if (cr == pr - 1 && cc == pc) dir = "up";
      else if (cr == pr + 1 && cc == pc) dir = "down";
      else if (cr == pr && cc == pc - 1) dir = "left";
      else if (cr == pr && cc == pc + 1) dir = "right";
      else {
        RCLCPP_ERROR(get_logger(), "Passo invalido no caminho reconstruido.");
        break;
      }
      if (!movimenta_robo(dir)) {
        RCLCPP_ERROR(get_logger(), "Falhou em mover para %s.", dir.c_str());
        break;
      }
      std::this_thread::sleep_for(50ms);
    }
  }
};

int main(int argc, char **argv) {
  // inicializa o ROS2 e executa o nó Desafio2.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Desafio2>();
  node->run();
  rclcpp::shutdown();
  return 0;
}
