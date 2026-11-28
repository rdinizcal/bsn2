# BSN2 - Body Sensor Network (ROS 2 Jazzy)

BSN2 is a ROS 2 Jazzy-based application for monitoring and processing sensor data from a body sensor network. It consists of four ROS 2 packages:

- `patient`
- `sensor`
- `central_hub`
- `bsn_interfaces`

This guide explains how to install, build, and run BSN2 using Docker for a streamlined and portable development environment.

## Prerequisites

Before proceeding, ensure you have the following installed on your system:

- [Docker](https://docs.docker.com/get-docker/)

## Installation & Setup

### 1. Clone the Repository

```sh
git clone git@github.com:rdinizcal/bsn2.git
cd bsn2
```

### 2. Build the Docker Image

```sh
docker build -t bsn2:latest .
```

### 3. Run the Container

To start an interactive session within the container:

```sh
docker run -it --rm bsn2:latest
```

This will start a container where ROS 2 is sourced, and you can run ROS 2 commands.

### 4. Running ROS 2 Nodes

Inside the running container, source the environment and run ROS 2 nodes:

```sh
source /opt/ros/jazzy/setup.bash
source /ros_ws/install/setup.bash
```

Run nodes (in different terminals)

```
ros2 run patient patient
ros2 run sensor thermometer
```

## Development Workflow

### Modifying Code

Changes to source files can be done locally and reflected inside the container if you mount the workspace as a volume:

```sh
docker run -it --rm -v $(pwd):/ros_ws bsn2:latest
```

If MacOS:

```sh
docker run -it --platform linux/amd64 bsn2:latest
```

### Rebuilding the Workspace

After modifying the code, rebuild using:

```sh
colcon build
source /ros_ws/install/setup.bash
```

### Stopping the Container

To exit and remove the container, use:

```sh
exit  # or Ctrl+D
```

### Using devcontainer in vscode

1. download docker extension
2. click on reopen in container
3. if setup.sh was not executed and make sure it is in LF, run in ros_ws directory:

```sh
bash src/.devcontainer/setup.sh
```

4. run the launch file:

```sh
source /ros_ws/install/setup.bash
ros2 launch central_hub emergency_detection_launch.py
```

## Contributing

To collaborate on BSN2 development:

1. Fork the repository.
2. Create a feature branch.
3. Commit changes and push to your branch.
4. Open a pull request.

## License

BSN2 is licensed under [TBD - specify license].

## Replicação dos experimentos da monografia

O estudo observa os comportamentos da Body Sensor Network no ROS 2 Jazzy e mede
a cobertura das execuções. O recorte comportamental da monografia tem seis
cenários e treze casos. Esta rodada usa as asserções de `unit_tests` de Richard
Viana, que também forneceu testes de pacotes, a infraestrutura BDD e as
evidências históricas de `bsn_traces`.
[Monografia consultada](https://github.com/gabrielbfranca/monografiaTg-Gabriel/tree/f84581cb4d5c6a044b7aa9565e87b06602aa1142) ·
[Testes de Viana](https://github.com/richardjlv/bsn2/tree/46cba804ef9faae3c8173a05f4246ee96b2f7dbf) ·
[Evidências históricas](https://github.com/richardjlv/bsn_traces/tree/bde8728ef9454a2e9d416bacd6e54279b392e2f6)

O branch `metrics` contém as medições estruturais anteriores. A integração com
`unit_tests` ocorreu em `4efc19b`. O checkout abaixo fixa `6dc0b4e`, onde
as asserções de origem foram restauradas. Os pacotes de produção são idênticos
aos do merge. O JUnit da referência de novembro, as reexecuções e as campanhas
exploratórias têm manifestos e identificadores próprios.
[Medições estruturais](https://github.com/rdinizcal/bsn2/tree/e06541e63788439303ec6e5aa3ed03178f06dda4) ·
[Merge de integração](https://github.com/rdinizcal/bsn2/commit/4efc19bf1f8ba2c331e0457e469bb1f54af4b36b) ·
[Auditoria e proveniência](reports/behavioral_validation/replication/audit.md)

### Ambiente e preparação

As execuções usaram Ubuntu 24.04.5 LTS em WSL2, ROS 2 Jazzy e o Python 3.12.3 do
sistema. As versões observadas incluem GCC/G++ 13.3.0, CMake 3.28.3, colcon-core
0.21.3, pytest 7.4.4, pytest-bdd 5.0.0, pytest-cov 4.1.0,
`launch_testing` 3.4.12, `launch_testing_ros` 0.26.13, rclpy 7.1.12,
`rmw_fastrtps_cpp` 8.4.4 e coverage.py 7.4.4.
[Pacotes instalados](reports/behavioral_validation/replication/native/packages-versions.tsv) ·
[Validação do ambiente](reports/behavioral_validation/replication/validation.md)

No Ubuntu 24.04, configure o repositório APT oficial do ROS 2 Jazzy pela
seção *Enable required repositories*. Use um Bash novo para carregar o Jazzy
e o overlay deste checkout. O repositório é a raiz do workspace colcon.
[Instalação oficial do Jazzy](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

```bash
sudo apt update
sudo apt install git build-essential cmake python3-colcon-common-extensions \
  python3-pytest python3-pytest-bdd python3-pytest-cov python3-coverage \
  python3-setuptools python3-pyparsing python3-yaml python3-numpy python3-lark \
  ros-jazzy-ros-base ros-jazzy-ament-cmake ros-jazzy-ament-lint-common \
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
  ros-jazzy-lifecycle-msgs ros-jazzy-launch-testing ros-jazzy-launch-testing-ros \
  ros-jazzy-rmw-fastrtps-cpp

git clone --branch metrics-bdd --single-branch https://github.com/rdinizcal/bsn2.git bsn2-replicacao
cd bsn2-replicacao
git switch --detach 6dc0b4eaa9eae05efef04734ff92f0ea86a4c54f
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --event-handlers console_cohesion+
source install/local_setup.bash
colcon list --base-paths .
ros2 pkg executables central_hub
ros2 pkg executables system_monitor
ros2 interface show bsn_interfaces/msg/SensorData
```

A compilação em checkout limpo identificou oito pacotes, incluindo `bsn_bdd`.
`--symlink-install` permite que os caminhos medidos pelo coverage.py resolvam
para as fontes do checkout. As campanhas usaram descoberta DDS local e sockets
UDP no loopback do Linux. Os passos negativos usam `pidfd` para sinalizar
somente o CentralHub aberto pelo próprio launch. O Docker das instruções
acima serve para executar a aplicação. A validação do procedimento abaixo
foi feita na sessão Ubuntu em WSL2.
[Log de compilação](reports/behavioral_validation/replication/native/colcon-build.log) ·
[Verificações do ambiente](reports/behavioral_validation/replication/native/components.log)

### Validação comportamental

`check_bsn.feature` contém BDD03, BDD04 e BDD05. `health_status.feature`
contém BDD08 e BDD09. `managing_system.feature` contém BDD15. Em `features/`,
os arquivos correspondentes `steps/test_*.py` definem os passos e as
asserções, e `test/test_*_bdd.py` abre o launch e chama o pytest interno.
O seletor lista BDD03/BSN-C01 (6 casos), BDD04/BSN-P09, BDD05/BSN-C02,
BDD08/BSN-P10, BDD09/BSN-C04 e BDD15/BSN-C07 (3 casos).
[Seletor dos treze casos](tools/behavioral_validation/sample.json) ·
[Critérios e limites dos oráculos](reports/behavioral_validation/replication/audit.md)

```bash
runner=tools/behavioral_validation/run_ros2.py
artefatos=$(mktemp -d)
printf '%s\n' "$artefatos"

# Listar os node IDs do pytest e salvar a seleção da amostra
python3 "$runner" --scope collect --output "$artefatos/coleta"
cat "$artefatos"/coleta/*/native/collect.log

# Treze casos, agrupados em seis montagens
python3 "$runner" --scope sample --domain 11 --output "$artefatos/amostra"

# Seleção por grupo de origem, com um launch por cenário
python3 "$runner" --scenario BDD03 --scenario BDD04 --scenario BDD05 \
  --domain 11 --output "$artefatos/grupos/check_bsn"
python3 "$runner" --scenario BDD08 --scenario BDD09 \
  --domain 11 --output "$artefatos/grupos/health_status"
python3 "$runner" --scenario BDD15 --domain 11 --output "$artefatos/grupos/managing_system"

# Um cenário e, separadamente, um caso parametrizado
python3 "$runner" --scenario BDD08 --domain 11 --output "$artefatos/bdd08"
bdd03=steps/test_check_bsn.py::test_the_central_hub_receives_the_vital_sign_reading_reported_by_a_body_sensor_bsnp08
python3 "$runner" --nodeid "$bdd03[the ECG sensor]" --domain 21 --output "$artefatos/ecg"

# Reexecutar somente os dois casos de BDD03 com capturas abreviadas na referência
python3 "$runner" --domain 21 --nodeid "$bdd03[the ECG sensor]" \
  --nodeid "$bdd03[the DBP sensor]" --output "$artefatos/reexecucao"

find "$artefatos" \( -path '*/inner/junit.xml' -o -name observations.jsonl -o -name launch.log \) -print
python3 tools/behavioral_validation/summarize_junit.py "$artefatos"/reexecucao/* \
  --output "$artefatos/reexecucao-junit"
```

Cada montagem usa um domínio DDS livre, a partir de `--domain`, e verifica o
grafo antes de iniciar. Execute os comandos em sequência ou reserve faixas
distintas para campanhas concorrentes. BDD05 e BDD09 interrompem
`emergency_detection` com `SIGKILL`. O runner inicia outra pilha quando muda
de montagem. Use `--individual` para abrir uma pilha por caso da amostra.
[Infraestrutura do executor](tools/behavioral_validation/README.md)

### Cobertura estrutural

Na mesma sessão e no mesmo checkout, execute as campanhas de interesse seguidas
da união. Cada comando recebe um diretório novo abaixo de `$artefatos`. O
retorno pode ser diferente de zero quando há falhas ou bloqueios. Examine
`manifest.json` e o JUnit antes de interpretar a cobertura. A união exige
`coverage.report_generated` nos dois manifestos de entrada.

```bash
python3 "$runner" --scope sample --individual --coverage --domain 31 --output "$artefatos/cobertura-amostra"
python3 "$runner" --scope bdd --coverage --domain 61 --output "$artefatos/cobertura-bdd"
python3 "$runner" --scope packages --coverage --domain 91 --output "$artefatos/cobertura-pacotes"
python3 tools/behavioral_validation/combine_coverage.py \
  "$artefatos"/cobertura-bdd/* "$artefatos"/cobertura-pacotes/* --output "$artefatos/cobertura-uniao"
```

O runner ativa `coverage.process_startup` via `sitecustomize` nas entradas
Python selecionadas dos nós ROS 2 e nos processos pytest dos testes de
pacotes. As raízes medidas são os módulos de `adaptation`, `central_hub`,
`patient`, `sensor`, `shared_components` e `system_monitor`. O denominador é
o conjunto de linhas executáveis e ramos reconhecidos por coverage.py
nessas raízes, com exclusão de `test_components` e `*_tests.py`.
O BDD, os launches e as interfaces geradas ficam fora desse recorte.
Cada campanha guarda perfis SQLite por PID e o banco combinado. Os casos
que encerram o hub com `SIGKILL` podem perder seu perfil. A união usa
`coverage combine --keep` sobre os bancos combinados de BDD e pacotes
depois de verificar fontes, configuração e integridade.
[Configuração e arquivos nativos](reports/behavioral_validation/replication/report.md#cobertura-estrutural) ·
[CLI do coverage.py](https://coverage.readthedocs.io/en/7.4.4/cmd.html)

### WMC e complexidade ciclomática

Para repetir a análise da §6.3, use um checkout separado das fontes medidas
em `metrics`, no commit `e06541e63788439303ec6e5aa3ed03178f06dda4`.
As instruções do checkout incluem o ambiente `.venv-metrics`, dependências
fixadas, Graphviz e a instalação do Omen usada pelo coletor como diagnóstico.
O CC dos métodos é o campo `CCN` da saída nativa do Lizard 1.26.0.
WMC é a soma desses valores para os métodos declarados pela classe, e
CC máx. é o maior valor entre eles. A associação por arquivo e linha está
em `methods.csv`. Os resultados anteriores estão preservados.
[Procedimento no commit medido](https://github.com/rdinizcal/bsn2/blob/e06541e63788439303ec6e5aa3ed03178f06dda4/tools/CLASS_MODULARITY.md) ·
[Dependências](tools/requirements-class-modularity.txt) ·
[Omen 4.30.0](https://github.com/panbanda/omen/releases/tag/omen-v4.30.0) ·
[Local do binário e hash da distribuição usada](tools/LCOM4.md#terceira-ferramenta-avaliada) ·
[Saída nativa do Lizard](https://github.com/rdinizcal/bsn2/blob/e06541e63788439303ec6e5aa3ed03178f06dda4/reports/class_modularity/lizard-native.csv)

```bash
sudo apt install python3-venv graphviz
metricas=$(mktemp -d)
git clone --branch metrics --single-branch https://github.com/rdinizcal/bsn2.git "$metricas/bsn2"
cd "$metricas/bsn2"
git switch --detach e06541e63788439303ec6e5aa3ed03178f06dda4
python3 -m venv .venv-metrics
.venv-metrics/bin/python -m pip install -r tools/requirements-class-modularity.txt
# Após colocar o binário executável Omen 4.30.0 em .venv-metrics/bin/omen
.venv-metrics/bin/omen --version
.venv-metrics/bin/python tools/collect_class_modularity.py
.venv-metrics/bin/python tools/summarize_class_modularity.py
```

### Evidências e interpretação

Cada diretório de execução traz o ID, o commit, o ambiente e a seleção em
`manifest.json`, `environment.txt` e `derived/selection.json`.
`commands.json` guarda argumentos, tempos e códigos de retorno. `sha256.json`
registra a integridade dos arquivos. Em `native/<montagem>/inner/`,
o JUnit registra os resultados das asserções e `observations.jsonl` registra
capturas e fases. O `launch.log` e o JUnit externo explicam a preparação.
Na cobertura, procure `coverage.ini`, os bancos em `coverage/raw/` das
montagens e `combined.sqlite`, `report.json`, `report.xml` e
`html/index.html` no diretório nativo agregado.
[Índice de evidências](reports/behavioral_validation/README.md) ·
[Tabelas e matriz de proveniência](reports/behavioral_validation/replication/report.md)

O Git ignora novas pastas de execução geradas pelo runner. Para conferir o
inventário completo das campanhas compactadas em um checkout novo, extraia
os logs individuais e perfis por processo nos diretórios de origem.
[Arquivos e comando de extração](reports/behavioral_validation/replication/report.md#logs-e-perfis-compactados)

`PASS` e `FAIL` vêm do JUnit interno. Um `FAIL` pode decorrer da asserção ou
da preparação ou captura, conforme as fases e logs. `NOT_RUN` indica caso
planejado sem resultado interno. `TIMEOUT` registra o limite excedido.
`INCONCLUSIVE` qualifica a evidência quando a captura é insuficiente,
preservando o resultado nativo. A descoberta DDS, a concorrência, as
transições do paciente e o término dos processos podem mudar os valores e a
cobertura. Replicar o procedimento significa reproduzir a seleção, as
condições documentadas e os critérios de análise.
[Validação e limitações](reports/behavioral_validation/replication/validation.md)

### Correspondência com a monografia

| Seção | Procedimento e artefatos |
| --- | --- |
| 5.3 Resultados da Identificação das Realizações dos Comportamentos | Inspeção retrospectiva dos cenários, interfaces, código e grafos publicados. O mapeamento de entidades do ROS 1 permanece como referência histórica. |
| 5.4 Reconstrução das Transformações de Migração e Implementação em ROS 2 | Inspeção em `83e3946` das fontes de ciclo de vida (T1), monitoramento (T2) e comunicação e processamento (T3). [Fontes e correspondência](reports/behavioral_validation/replication/report.md#correspondência-com-a-monografia) |
| 5.5.1 Preparação dos testes e delimitação dos comportamentos | `--scope collect`, [seletor da amostra](tools/behavioral_validation/sample.json), fixtures e executores em `features/test`. |
| 5.5.2 Interpretação dos oráculos e correspondência entre as versões | Inspeção de Gherkin, passos e [auditoria das asserções, preparação e captura](reports/behavioral_validation/replication/audit.md). |
| 5.5.3 Confronto das evidências de execução | `--scope sample` e os dois `--nodeid` de BDD03. [JUnit, observações e resultados](reports/behavioral_validation/replication/report.md#execuções-com-os-oráculos-de-origem) |
| 6.2 RQ2 – Preservação Comportamental | Releitura das evidências de execução e cobertura histórica. [Campanhas ROS 2 desta rodada](reports/behavioral_validation/replication/report.md#cobertura-estrutural) |
| 6.3 RQ3 – Caracterização das Transformações de Migração | [Lizard, WMC e CC máx. em `metrics`](reports/behavioral_validation/replication/report.md#wmc-e-complexidade-ciclomática). |

O registro de limitações detalha o `TypeError` do SystemMonitor, as janelas
de captura, a descoberta DDS, a prontidão do enactor e a perda de perfis.
A comparação da monografia usa resultados históricos de ROS 1.
O estudo desta rodada executa somente ROS 2. O branch local
`metrics-bdd-feature-location` guarda o ensaio exploratório de rastreamento.
[Resultados e limitações](reports/behavioral_validation/replication/report.md) ·
[Procedimentos efetivamente verificados](reports/behavioral_validation/replication/validation.md)
