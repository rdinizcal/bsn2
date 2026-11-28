# Validação comportamental da BSN no ROS 2

## Ambiente

Use ROS 2 Jazzy, Python 3, colcon, pytest, pytest-bdd e launch_testing. O relatório inclui a versão efetivamente carregada. O build `--symlink-install` é usado para que as fontes Python da aplicação e as fontes reportadas pelo coverage.py apontem para o checkout.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --event-handlers console_cohesion+
source install/local_setup.bash
```

O executor usa `rmw_fastrtps_cpp` e descoberta local. Reserve uma faixa livre de domínios DDS, a partir de `--domain`, para a campanha. Cada montagem incrementa o domínio. A fixture de indisponibilidade exige o PID entregue pelo launch_testing e usa `pidfd` no Linux. Para executar esses passos com um launch manual, forneça o PID do processo `emergency_detection` daquele launch em `BSN_BDD_HUB_PID`.

## Coleta e execução

```bash
python3 tools/behavioral_validation/run_ros2.py --scope collect
python3 tools/behavioral_validation/run_ros2.py --domain 31
python3 tools/behavioral_validation/run_ros2.py --domain 31 \
  --nodeid 'steps/test_check_bsn.py::test_the_central_hub_receives_the_vital_sign_reading_reported_by_a_body_sensor_bsnp08[the thermometer]'
```

O fluxo de `metrics-bdd` usa os oráculos de `unit_tests`. O SHA do manifesto identifica a fonte exata de cada ensaio. A rodada de referência foi executada no commit `9c7a955a287320a49717a63f4093c5284e528f67`. Para reproduzir um ensaio arquivado com os oráculos revisados, faça o build no SHA indicado no manifesto daquele ensaio e use o comando ali registrado. O arquivo [sample.json](sample.json) relaciona os seis IDs a 13 node IDs completos. O runner verifica sua presença na coleta nativa. Use `--scenario` para escolher um ou mais IDs BDD e `--individual` para cada caso receber seu próprio launch. Use `--scope bdd --nodeid <id>` para repetir um caso complementar coletado.

Cada execução registra `manifest.json`, `commands.json`, `environment.txt`, estado Git, logs e hashes. Em `native/<montagem>/inner/`, `junit.xml`, `stdout.log` e `stderr.log` vêm do pytest interno. `observations.jsonl` registra fases do pytest, os dados usados pelo oráculo e falhas de preparação e captura. `launch.log` registra o estado ativo, processos, encerramentos e diagnósticos ROS, além do resultado externo. Observe os dois níveis ao interpretar falhas. Um JUnit com XPASS também exige consulta à fase pytest e ao resumo de terminal para distinguir o modo não estrito.

```bash
python3 tools/behavioral_validation/summarize_junit.py <diretório-da-execução> \
  --output <diretório-novo-para-a-derivação>
python3 -m pytest -vv tools/behavioral_validation/test_evidence.py
```

O extrator confere os hashes antes da leitura, relaciona `testcase.@classname` e `@name` ao node ID completo e registra o resultado nativo e a interpretação. Na saída derivada, `INCONCLUSIVE` representa um caso com evidência de estímulo ou captura insuficiente, incluindo o encerramento da captura avaliada antes da janela nominal. `NOT_RUN` registra o caso planejado sem JUnit interno, com a etapa disponível no campo `category`. As durações vêm de `testcase.@time`. Os testes unitários verificam a interpretação de resultados JUnit e a combinação de dois perfis com ramos complementares.

## Cobertura

```bash
python3 tools/behavioral_validation/run_ros2.py --scope sample --individual --coverage --domain 31
python3 tools/behavioral_validation/run_ros2.py --scope bdd --coverage --domain 61
python3 tools/behavioral_validation/run_ros2.py --scope packages --coverage --domain 91
python3 tools/behavioral_validation/combine_coverage.py <execução-bdd> <execução-pacotes>
```

O coverage.py é iniciado por `coverage.process_startup()` nos executáveis da BSN e, na suíte de pacotes, nos processos pytest que importam a produção. O runner desativa o pytest-cov nessa suíte para usar a mesma configuração multiprocesso. O escopo inclui os módulos dos seis pacotes Python de produção. Os padrões `*/test_components/*` e `*/*_tests.py` excluem utilitários de teste instalados. `features/`, os wrappers de instalação e as interfaces geradas de `bsn_interfaces` ficam fora das raízes configuradas. [Medição de subprocessos](https://coverage.readthedocs.io/en/7.4.4/subprocess.html)

Os perfis SQLite por PID ficam em `coverage/raw/`, e o inventário deriva `profiles.json` pela API `CoverageData` e pelo PID em `launch.log`. O runner usa `coverage combine --keep` e gera JSON por montagem, além de JSON, XML, HTML, texto e SQLite combinado por campanha. A união usa os bancos combinados da suíte BDD e da suíte de pacotes e verifica a identidade das fontes e do escopo. Consulte `totals.covered_lines` dividido por `totals.num_statements`, e `totals.covered_branches` dividido por `totals.num_branches`. Um processo interrompido por `SIGKILL` pode ficar sem perfil. A coluna de linhas inclui a inicialização, a execução dos testes e o encerramento dos processos que gravaram dados. [Comandos do coverage.py](https://coverage.readthedocs.io/en/7.4.4/cmd.html)

A suíte BDD completa tenta executar as oito features coletadas. Os cinco casos de adaptação de `managing_system` recebem lançamentos independentes. O launch de origem e as verificações de prontidão determinam se o enactor está disponível. O runner registra casos bloqueados na inicialização como `NOT_RUN`. O launch auxiliar de BSN-P03 fica em `features/test/launch/`. [Proveniência das adaptações](../../reports/behavioral_validation/oracle_analysis/revisions.md)

Para regenerar as tabelas comparativas dos ensaios arquivados, use os diretórios já registrados.

```bash
python3 tools/behavioral_validation/consolidate.py \
  --original <referência> --revised <primeira-rodada-revisada> --retry <repetição> \
  --sample <cobertura-amostra> --bdd <cobertura-bdd> --packages <cobertura-pacotes> \
  --union <cobertura-união> --output <diretório-novo>
```
