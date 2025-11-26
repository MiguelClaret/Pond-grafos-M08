# Ponderada – Planner ROS2 para Culling Games

## Video de explicação nesse [link](https://drive.google.com/file/d/14EpOtysGGYy7EPuJ4PUk_NK6KjD3fBwo/view?usp=sharing)

Este pacote `ponderada` implementa dois desafios de navegação para o jogo Culling Games em ROS2.

- **Desafio 1 (`desafio1`)**: obtém o mapa completo via serviço `/get_map`, planeja o caminho ótimo com BFS e executa movimentos via `/move_command`.
- **Desafio 2 (`desafio2`)**: mapeia o labirinto usando apenas o tópico `/culling_games/robot_sensors` (sensores locais), evita entrar no alvo durante o mapeamento, reinicia o jogo e executa o menor caminho calculado com o mapa aprendido.

## Pré-requisitos
- ROS2 (Jazzy ou compatível) e `colcon` instalados.

## Estrutura do pacote
- `src/desafio1.cpp`: nó `Desafio1Node` que chama `/get_map`, reconstrói a grade, roda `bfs_plan` e executa via `/move_command`.
- `src/desafio2.cpp`: nó `ExplorerNode` que assina `/culling_games/robot_sensors`, explora com DFS incremental, chama `/reset` e depois executa o caminho mínimo via `/move_command`.
- `src/path_planning.cpp` + `include/path_planning.hpp`: implementação do BFS (`bfs_plan`) usado por ambos os desafios.
- `CMakeLists.txt`: registra executáveis `desafio1` e `desafio2`.

## Como compilar
No diretório raiz do repositório:
```bash
cd culling_games
colcon build
source install/setup.bash   # ou setup.zsh, conforme seu shell
```

## Como rodar
- **Primeiro de tudo** rode o mapa:
    ```bash
  ros2 run cg maze&
  ```
- **Desafio 1** (usa o serviço de mapa completo):
  ```bash
  ros2 run ponderada desafio1
  ```
- **Desafio 2** (exploração por sensores):
  ```bash
  ros2 run ponderada desafio2
  ```


