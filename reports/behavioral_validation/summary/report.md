# Síntese para a monografia

Os ensaios usaram a versão ROS 2 Jazzy de `metrics-bdd`. O merge de entrada tem os commits `e06541e` de `metrics` e `46cba80` de `unit_tests` como pais. Os dados de execução estão associados ao SHA de cada manifesto. A correspondência contratual usa a tabela da tarefa e o Gherkin, e a conferência com o trecho do Apêndice B permanece pendente. [Relatório de integração](../integration/report.md) · [Matriz dos oráculos](../oracle_analysis/original.md)

## Resultados comportamentais

| Execução | Escopo | JUnit e interpretação |
|---|---|---|
| Referência original sem cobertura | 13 casos | 13 PASS nativos. Duas capturas de BDD03 terminaram antes da janela de 12 s, com interpretação inconclusiva. [Referência](../ros2/original/20261128T170319Z-c1ca1b43/report.md) |
| Primeira execução revisada sem cobertura | 13 casos | 12 PASS. BDD05 falhou no controle positivo por ausência de leituras do oxímetro na captura e ficou inconclusivo. [Revisada](../ros2/revised/20261128T171300Z-5378b050/report.md) |
| Repetição sem cobertura | BDD05 e BDD09 | 2 PASS. Presença de leituras válidas e silêncio da saída do hub durante as janelas de indisponibilidade. [Repetição](../ros2/revised/20261128T172308Z-651859e2/report.md) |
| Amostra instrumentada | 13 casos, processos reiniciados a cada caso | 13 PASS. Cada caso tem JUnit interno, janela registrada e cobertura de produção. [Casos compilados](tables/bdd_cases.csv) · [Manifesto](../coverage/sample/20261128T172307Z-aa2da275/manifest.json) |
| Suíte BDD instrumentada | 51 casos | 37 PASS, 4 FAIL nativos, 9 XFAIL e 1 XPASS. Uma falha nativa é de timeout na publicação pela CLI. A falha de aumento de taxa ocorreu em uma janela afetada pelo relógio. [Casos e categorias](tables/bdd_cases.csv) · [Manifesto](../coverage/bdd/20261128T172308Z-e6e705d3/manifest.json) |
| Testes de pacotes instrumentados | 421 testes | 399 PASS, 13 FAIL, 7 SKIP e 2 XFAIL. [Lista por pacote](tables/package_cases.csv) · [Resumo nativo do colcon](../coverage/packages/20261128T172109Z-7c9c102f/native/colcon-test-result.log) |

BDD15 confirma a topologia dos três canais de registro. Os relatórios também registram um `TypeError` no executor de `SystemMonitor` durante a consulta de estado. Esses dados mostram por que o grafo pode anunciar endpoints enquanto os callbacks da produção apresentam uma falha. [Grafo de BDD15](../ros2/original/20261128T170319Z-c1ca1b43/native/BDD15/inner/observations.jsonl) · [Traceback do monitor](../ros2/original/20261128T170319Z-c1ca1b43/native/BDD03/launch.log#L707)

As reexecuções instrumentadas verificaram os dois casos afetados pela diferença entre o relógio de calendário e o monotônico. BDD08 passou novamente. O caso complementar de aumento de taxa voltou a falhar no Then que espera o comando de adaptação. [Reexecuções e condições](../coverage/report.md#descontinuidade-de-tempo)

## Associação com o texto

| Seção | Material e limite interpretativo |
|---|---|
| 5.2 — Especificação comportamental | Seis cenários e 13 casos. Os identificadores contratuais da amostra foram associados aos títulos e parâmetros efetivamente coletados. [Matriz](../oracle_analysis/original.md) · [Coleta nativa](../ros2/original/20261128T170319Z-c1ca1b43/native/collect.log) |
| 5.3 — Identificação das realizações | A matriz de Feature Location do branch `metrics-bdd-feature-location` vincula passos, interfaces ROS, entidades, linhas de corpo e perfis por processo. No ensaio do termômetro, os dados de mensagem distinguem a presença e a ausência de propagação. A cobertura dos métodos centrais é compatível com os dois casos, pois os demais sensores continuaram ativos. |
| 5.4 — Transformações de migração | T1 aparece no ciclo de vida de `RosComponent`, seus gerenciadores e callbacks. T2 aparece nos canais e no acompanhamento pretendido pelo monitor, com a falha da consulta de estado observada. T3 aparece na composição e delegação de Sensor e CentralHub, incluindo os Factory Methods dos gerenciadores. [Transformações e fontes](../integration/report.md) |
| 5.5.1 — Preparação dos testes | Build Jazzy, versões, laços de prontidão, configuração e isolamento DDS. Uso de pytest-bdd, launch_testing, subprocessos com JUnit e coverage.py na produção. [Preparação](../preparation/report.md) · [Reprodução](../../../tools/behavioral_validation/README.md) |
| 5.5.2 — Interpretação dos oráculos | O pareamento temporal e a confirmação da continuidade de leituras tornam os positivos e negativos mais informativos. BDD08 registra variação observada e associação com o campo de temperatura. BDD15 conserva a asserção do grafo. [Oráculos e revisões](../oracle_analysis/revisions.md) |
| 5.5.3 — Confronto das evidências | Os ensaios originais, revisados, repetidos e instrumentados têm JUnit e observações próprios. As evidências são da versão ROS 2, preparadas para uma comparação posterior. [Casos compilados](tables/bdd_cases.csv) |
| 6.1 — RQ1 | A aplicação parcial da Ground Truth Comportamental mostrou que a repetição isolada e o registro da observação permitem distinguir uma precondição inconclusiva de uma violação do oráculo. BDD05 fornece esse exemplo com a falha no controle positivo e a repetição sob descoberta registrada. [BDD05 inicial](../ros2/revised/20261128T171300Z-5378b050/native/BDD05/inner/junit.xml) · [Repetição](../ros2/revised/20261128T172308Z-651859e2/native/BDD05/inner/junit.xml) |
| 6.2 — RQ2 | Cobertura da amostra de 66,08% das linhas e 49,77% dos ramos. A suíte BDD sobe para 70,61% e 51,58%. A união com pacotes chega a 84,49% e 70,59%. Os escopos medem abrangência estrutural em processos que persistiram dados. [Cobertura e denominadores](../coverage/report.md) |
| 6.3 — RQ3 | A inspeção sustenta as relações de composição e delegação, e a cobertura por PID observa corpos de métodos no termômetro e no hub. O remapeamento da publicação altera a saída visível e preserva o exercício do código comum por outros sensores. O contraste exploratório carece de poder para atribuição causal pelo diferencial de linhas. |

## Materiais de reprodução

As tabelas para o texto estão em [LaTeX](tables/tables.tex), com [JSON da consolidação](tables/results.json), [CSV de casos BDD](tables/bdd_cases.csv), [CSV de testes de pacotes](tables/package_cases.csv) e [CSV de cobertura](tables/coverage.csv). Os CSVs incluem caminhos dos relatórios originais. Cada campanha preserva suas observações, comandos e hashes. Os materiais de Richard integram a proveniência histórica e documentam revisões já conhecidas. [Materiais históricos](../oracle_analysis/revisions.md)
