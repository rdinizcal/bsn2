# Preparação dos ensaios

Em 28 de novembro de 2026, no fuso de São Paulo, o build com ROS 2 Jazzy compilou os oito pacotes do checkout. O colcon preservou argumentos, fluxos por pacote, eventos e avisos. [Diretório nativo do build](native/colcon-build/) · [Log completo](native/colcon-build/logger_all.log)

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --event-handlers console_cohesion+
source install/local_setup.bash
```

A coleta sem ativar o overlay falhou em `test_managing_system.py` por falta das interfaces geradas `bsn_interfaces`. O erro foi reproduzido partindo de um shell com Jazzy e sem o overlay. O runner registra a versão das ferramentas, os caminhos dos overlays e o domínio DDS em cada execução. O ambiente gerenciado bloqueia a abertura de sockets UDP no modo padrão. Os testes foram executados com loopback autorizado, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` e `rmw_fastrtps_cpp`. [Falha de coleta](native/collect-without-overlay.log) · [Ambiente do ensaio original](../ros2/original/20261128T170319Z-c1ca1b43/environment.txt)

O commit local `9c7a955a287320a49717a63f4093c5284e528f67` precedeu a referência experimental. O harness passou a selecionar node IDs nativos, registrar JUnit interno, logs e observações, e sinalizar somente o processo do hub do launch corrente com o mesmo `SIGKILL` do teste original. O executor de BDD15 selecionado exige `logger` e `node_monitor`. O executor integral mantém as precondições de adaptação. Os passos de aceitação e seus predicados permaneciam na formulação de `unit_tests`.
