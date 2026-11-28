# Replicação observacional da BSN no ROS 2

O checkout `6dc0b4e` restaura as asserções de `unit_tests`. As novas execuções mantiveram esse código e a configuração de produção. A monografia examinada está fixada em `f84581c`. Os artefatos de execução identificam a fonte, os comandos, a versão das ferramentas, os domínios DDS e a integridade dos arquivos. [Monografia no commit consultado](https://github.com/gabrielbfranca/monografiaTg-Gabriel/tree/f84581cb4d5c6a044b7aa9565e87b06602aa1142) · [Instruções de replicação](../../../README.md#replicação-dos-experimentos-da-monografia) · [Auditoria dos oráculos](audit.md) · [Matriz de proveniência](provenance.csv)

## Execuções com os oráculos de origem

| Rodada | Commit da execução | Resultado |
| --- | --- | --- |
| Referência `20261128T170319Z-c1ca1b43` | `9c7a955` | 13 PASS no JUnit interno. A análise da captura de ECG e pressão diastólica identificou dois casos inconclusivos. [Manifesto](../ros2/original/20261128T170319Z-c1ca1b43/manifest.json) · [Casos com origem no JUnit](../ros2/original/20261128T170319Z-c1ca1b43/derived/interpretation/cases.csv) |
| Reexecução `20261128T183645Z-bdbb8e9c` | `6dc0b4e` | ECG e pressão diastólica aprovados, cada um com montagem independente no checkout limpo. [Manifesto](../ros2/original/20261128T183645Z-bdbb8e9c/manifest.json) · [JUnit ECG](../ros2/original/20261128T183645Z-bdbb8e9c/native/BDD03-02/inner/junit.xml) · [JUnit pressão diastólica](../ros2/original/20261128T183645Z-bdbb8e9c/native/BDD03-05/inner/junit.xml) |
| Amostra com cobertura `20261128T183533Z-88e1683f` | `6dc0b4e` | 13 PASS, com uma montagem por caso. [Manifesto](../coverage/original/sample/20261128T183533Z-88e1683f/manifest.json) · [Casos com origem no JUnit](../coverage/original/sample/20261128T183533Z-88e1683f/derived/junit/cases.csv) |
| Campanha da suíte BDD `20261128T183532Z-9df4bd76` | `6dc0b4e` | 51 coletados. O JUnit interno registrou 31 PASS, 1 FAIL e 8 XFAIL. Outros 11 casos ficaram em NOT_RUN pela ausência de enactor na prontidão. [Manifesto](../coverage/original/bdd/20261128T183532Z-9df4bd76/manifest.json) · [Casos com origem no JUnit](../coverage/original/bdd/20261128T183532Z-9df4bd76/derived/junit/cases.csv) · [Prontidão da montagem de topologia](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/managing_system-topology/launch.log#L7131) |

O caso complementar `test_reading_persisted_in_knowledge_repository` falhou na asserção. A janela registrou 12 linhas do termômetro, 67 linhas do hub e zero linhas em `/persist` com o filtro do termômetro. Seis casos de topologia em `managing_system`, incluindo os três de BDD15, e cinco casos de adaptação ficaram sem JUnit interno. A montagem dedicada de BDD15 usada na amostra verificou os dois nós do cenário e executou seus casos. Os XFAIL da suíte pertencem aos testes de origem. [JUnit da persistência](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/data_persistance/inner/junit.xml) · [Captura da persistência](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/data_persistance/inner/observations.jsonl#L6-L11) · [Prontidão da suíte](https://github.com/rdinizcal/bsn2/blob/6dc0b4eaa9eae05efef04734ff92f0ea86a4c54f/features/test/test_managing_system_bdd.py#L37-L47)

| Cenário e contrato | Viana, ROS 2 histórico | Referência de novembro | Reexecução sem cobertura | Amostra com cobertura |
| --- | ---: | --- | --- | ---: |
| BDD03 / BSN-C01 | 6 PASS | 6 PASS, com 2 capturas inconclusivas | ECG e pressão diastólica PASS | 6 PASS |
| BDD04 / BSN-P09 | 1 PASS | 1 PASS | — | 1 PASS |
| BDD05 / BSN-C02 | 1 PASS | 1 PASS | — | 1 PASS |
| BDD08 / BSN-P10 | 1 PASS | 1 PASS | — | 1 PASS |
| BDD09 / BSN-C04 | 1 PASS | 1 PASS | — | 1 PASS |
| BDD15 / BSN-C07 | 3 PASS | 3 PASS | — | 3 PASS |

As colunas mantêm o resultado do JUnit e a interpretação da captura separadamente. Na referência, BDD04 registrou 23 valores distintos de risco coincidentes entre as interfaces, entre 73,50 e 90,23. BDD05 registrou 11 linhas do oxímetro e nenhuma do hub, e BDD09 registrou 4 linhas do termômetro e nenhuma do hub. A verificação de risco se limita à faixa instanciada, e as ausências observadas se limitam às janelas e aos campos dos oráculos. [Casos por execução](tables/behavior.csv) · [Casos históricos](tables/historical-bdd.csv) · [Observações BDD04](../ros2/original/20261128T170319Z-c1ca1b43/native/BDD04/inner/observations.jsonl#L5-L8) · [Observações BDD05](../ros2/original/20261128T170319Z-c1ca1b43/native/BDD05/inner/observations.jsonl#L6-L8) · [Observações BDD09](../ros2/original/20261128T170319Z-c1ca1b43/native/BDD09/inner/observations.jsonl#L5-L6)

### Captura de ECG e pressão diastólica

As durações abaixo são as registradas pela captura, incluindo o fechamento da CLI, com janela nominal de 12 s. A contagem de valores em comum usa a interseção das colunas capturadas, como a asserção de BDD03.

| Caso e rodada | Sensor, duração e linhas | Hub, duração e linhas | Valores distintos em comum |
| --- | --- | --- | ---: |
| ECG, referência | 9,65 s · 9 | 9,38 s · 51 | 8 |
| ECG, reexecução | 12,19 s · 10 | 12,17 s · 66 | 10 |
| Pressão diastólica, referência | 8,83 s · 8 | 8,83 s · 27 | 6 |
| Pressão diastólica, reexecução | 12,20 s · 11 | 12,24 s · 64 | 10 |

Na referência, as duas CLIs relevantes para ECG reportaram erro de contexto do ROS ao inicializar o *wait set*. Em pressão diastólica, ambas registraram retorno 15 e stderr vazio. A causa da janela abreviada desse caso permanece indeterminada. Nas reexecuções, as janelas previstas foram atingidas. O encerramento do launch também registrou saídas anormais, como `-11` no sensor abps e `-6` no paciente, depois do retorno zero do pytest interno da pressão diastólica. [Durações, campos e linhas das observações](tables/bdd03-captures.csv) · [Captura original](../ros2/original/20261128T170319Z-c1ca1b43/native/BDD03/inner/observations.jsonl) · [Encerramento da reexecução](../ros2/original/20261128T183645Z-bdbb8e9c/native/BDD03-05/launch.log#L14531-L14960)

### Variação observada de patient_status

Em BDD08, o oráculo de origem testou presença e validade de percentuais. Após a execução, os valores de `assertion_input.topic_data["/target_system_data"]["patient_status"]` foram convertidos com `float` para contar valores distintos e obter os extremos. As leituras foram contadas pelo campo `sensor_datapoint` do termômetro.

| Rodada | Leituras do termômetro | Valores de patient_status | Valores distintos | Mínimo e máximo aproximados |
| --- | ---: | ---: | ---: | --- |
| Referência | 11 | 63 | 22 | 61,24 a 75,81 |
| Amostra com cobertura | 8 | 65 | 21 | 32,29 a 45,72 |
| Campanha da suíte BDD | 10 | 61 | 31 | 5,47 a 70,77 |

Houve variação nas três séries capturadas. Trata-se de observação posterior. As séries do termômetro e do hub têm taxas distintas e esses números deixam em aberto a relação entre uma leitura específica e o estado agregado. [Tabela com seletores e precisão de origem](tables/patient-status.csv) · [Observações da referência](../ros2/original/20261128T170319Z-c1ca1b43/native/BDD08/inner/observations.jsonl#L10) · [Observações da amostra](../coverage/original/sample/20261128T183533Z-88e1683f/native/BDD08-01/inner/observations.jsonl#L10) · [Observações da suíte](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/health_status/inner/observations.jsonl#L10)

### Falha do SystemMonitor

O traceback mostra `check_heartbeats` chegando a `check_state_helper` e passando a classe de serviço `GetState` para `call_async`. O cliente de rclpy 7.1.12 levanta `TypeError` nessa chamada. A exceção ocorre na thread de `executor.spin`. A thread principal mantém o nó vivo, de modo que os endpoints podem permanecer visíveis mesmo com o processamento de callbacks interrompido. A falha aparece na referência, inclusive em BDD15, e nas duas reexecuções. Ela delimita a evidência de T2 e o alcance da aprovação de BDD15. A origem da falha de `/persist` fica em aberto. [Código do monitor](https://github.com/rdinizcal/bsn2/blob/6dc0b4eaa9eae05efef04734ff92f0ea86a4c54f/system_monitor/system_monitor/node_monitor.py#L262-L335) · [Traceback BDD15](../ros2/original/20261128T170319Z-c1ca1b43/native/BDD15/launch.log#L694-L704) · [Traceback na reexecução](../ros2/original/20261128T183645Z-bdbb8e9c/native/BDD03-05/launch.log#L682-L690)

## Cobertura estrutural

Coverage.py 7.4.4 reportou 54 módulos Python, com 3.140 linhas executáveis e 884 ramos. As raízes e omissões estão no `coverage.ini`. As porcentagens usam `totals.covered_lines / num_statements` e `totals.covered_branches / num_branches`, cada uma multiplicada por 100. Os dados incluem a preparação, o tráfego concorrente e o encerramento dos processos que gravaram perfis. [Denominador por arquivo](tables/coverage-sources.csv) · [Tabela com campos do JSON](tables/coverage.csv) · [Configuração da campanha BDD](../coverage/original/bdd/20261128T183532Z-9df4bd76/coverage.ini)

| Campanha | Linhas executadas / executáveis | Ramos executados / possíveis | Relatórios nativos |
| --- | ---: | ---: | --- |
| Amostra `20261128T183533Z-88e1683f` | 2.064 / 3.140 · 65,73% | 432 / 884 · 48,87% | [JSON](../coverage/original/sample/20261128T183533Z-88e1683f/native/coverage/report.json) · [XML](../coverage/original/sample/20261128T183533Z-88e1683f/native/coverage/report.xml) · [HTML](../coverage/original/sample/20261128T183533Z-88e1683f/native/coverage/html/index.html) |
| Suíte BDD, 40 de 51 casos com JUnit interno, `20261128T183532Z-9df4bd76` | 2.015 / 3.140 · 64,17% | 419 / 884 · 47,40% | [JSON](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/coverage/report.json) · [XML](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/coverage/report.xml) · [HTML](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/coverage/html/index.html) |
| Testes de pacotes arquivados `20261128T172109Z-7c9c102f` | 2.485 / 3.140 · 79,14% | 568 / 884 · 64,25% | [JSON](../coverage/packages/20261128T172109Z-7c9c102f/native/coverage/report.json) · [XML](../coverage/packages/20261128T172109Z-7c9c102f/native/coverage/report.xml) · [HTML](../coverage/packages/20261128T172109Z-7c9c102f/native/coverage/html/index.html) |
| União da campanha BDD e pacotes `20261128T184836Z-8d847860` | 2.615 / 3.140 · 83,28% | 608 / 884 · 68,78% | [JSON](../coverage/original/union/20261128T184836Z-8d847860/native/report.json) · [XML](../coverage/original/union/20261128T184836Z-8d847860/native/report.xml) · [HTML](../coverage/original/union/20261128T184836Z-8d847860/native/html/index.html) |

A campanha reutilizada de pacotes executou 421 testes em `3f4bf04` e registrou 399 PASS, 13 FAIL, 7 SKIP e 2 XFAIL. Antes da união, foram conferidos o SHA-256 dos bancos, 63 entradas idênticas de fonte no escopo configurado, o mesmo bootstrap, a versão do coverage.py e a igualdade byte a byte de `coverage.ini`. Ambos os bancos têm arcos e usam caminhos absolutos resolvidos no mesmo checkout. Os 54 arquivos e os denominadores por arquivo coincidem nos dois JSONs. A união usa os bancos BDD e pacotes via `coverage combine --keep`, e a fonte BDD inclui a inicialização dos grupos onde o pytest interno foi bloqueado. [Resultado nativo dos pacotes](../coverage/packages/20261128T172109Z-7c9c102f/native/colcon-test-result.log) · [Verificações de compatibilidade](compatibility.json) · [Manifesto da união](../coverage/original/union/20261128T184836Z-8d847860/manifest.json) · [Comandos da união](../coverage/original/union/20261128T184836Z-8d847860/commands.json)

Os bancos individuais estão em `native/<montagem>/coverage/raw/` nas campanhas BDD e em `native/coverage/raw/` na campanha de pacotes. Cada montagem instrumentada com perfis tem inventário, banco combinado e JSON próprios. As campanhas agregadas guardam também `combined.sqlite`, XML, HTML e logs nativos. `manifest.json`, `commands.json`, `environment.txt` e `sha256.json` acompanham cada rodada instrumentada. A união guarda os hashes das entradas e seus próprios relatórios nativos. [Manifesto da amostra](../coverage/original/sample/20261128T183533Z-88e1683f/manifest.json) · [Manifesto da suíte](../coverage/original/bdd/20261128T183532Z-9df4bd76/manifest.json) · [Manifesto dos pacotes](../coverage/packages/20261128T172109Z-7c9c102f/manifest.json)

### Logs e perfis compactados

Os logs individuais do ROS e os bancos SQLite por processo estão reunidos em arquivos por campanha. Os manifestos, JUnit, observações, logs principais de launch e relatórios agregados podem ser consultados diretamente. A extração recupera as entradas originais de `sha256.json`.

| Campanha | Arquivo |
| --- | --- |
| Amostra com cobertura | [Logs e perfis](../coverage/original/sample/20261128T183533Z-88e1683f/native-extra.tar.gz) |
| Suíte BDD com cobertura | [Logs e perfis](../coverage/original/bdd/20261128T183532Z-9df4bd76/native-extra.tar.gz) |
| Reexecução de ECG e pressão diastólica | [Logs](../ros2/original/20261128T183645Z-bdbb8e9c/native-extra.tar.gz) |

Num checkout novo, extraia o arquivo antes de usar as ferramentas que conferem o inventário completo. Execute na raiz do repositório e substitua `execucao` pelo diretório da campanha desejada.

```bash
execucao=reports/behavioral_validation/coverage/original/sample/20261128T183533Z-88e1683f
tar -xzf "$execucao/native-extra.tar.gz" -C "$execucao"
```

### Processos sem perfil

A conferência cruzou os PIDs iniciados no launch com os sufixos dos bancos persistidos. A amostra tem 167 perfis de 169 processos lançados. A suíte tem 158 de 160. Os quatro perfis ausentes são do CentralHub interrompido pelos próprios passos negativos, com retorno `-9`. Os seis processos de teste dos pacotes persistiram seus bancos. Cobertura executada nos processos interrompidos só pode aparecer na agregação se algum outro perfil também registrar aquelas regiões. [Tabela de PIDs, sinais e registros](tables/missing-profiles.csv) · [Inventário dos pacotes](../coverage/packages/20261128T172109Z-7c9c102f/native/coverage/profiles.json)

| Campanha | Caso | PID sem perfil | Evidência |
| --- | --- | ---: | --- |
| Amostra | BDD05 | 116418 | [Inventário](../coverage/original/sample/20261128T183533Z-88e1683f/native/BDD05-01/coverage/profiles.json) · [Saída do processo](../coverage/original/sample/20261128T183533Z-88e1683f/native/BDD05-01/launch.log#L14412) |
| Amostra | BDD09 | 119712 | [Inventário](../coverage/original/sample/20261128T183533Z-88e1683f/native/BDD09-01/coverage/profiles.json) · [Saída do processo](../coverage/original/sample/20261128T183533Z-88e1683f/native/BDD09-01/launch.log#L12561) |
| Suíte BDD | BDD05 | 106112 | [Inventário](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/check_bsn/coverage/profiles.json) · [Saída do processo](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/check_bsn/launch.log#L52493) |
| Suíte BDD | BDD09 | 112220 | [Inventário](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/health_status/coverage/profiles.json) · [Saída do processo](../coverage/original/bdd/20261128T183532Z-9df4bd76/native/health_status/launch.log#L16377) |

## Correspondência com a monografia

A numeração foi conferida nos capítulos ativos da fonte LaTeX. O índice registra o caminho e a linha de cada título, excluindo os blocos comentados. [Títulos e linhas](monograph-sections.tsv) · [SHA da monografia](native/monograph-head.txt)

| Seção | Fonte e correspondência verificadas |
| --- | --- |
| 5.3 Resultados da Identificação das Realizações dos Comportamentos | A seção inicia pelos seis cenários e suas interfaces. O exemplo de BDD03 com termômetro e a delimitação das responsabilidades foram reconstruídos por inspeção do código legado e dos grafos da monografia. No ROS 2, a correspondência observável parte das features, dos passos, de `interface_map.py` e dos registros dos tópicos. [Seção 5.3](https://github.com/gabrielbfranca/monografiaTg-Gabriel/blob/f84581cb4d5c6a044b7aa9565e87b06602aa1142/tex/5_resultados.tex#L162-L244) · [Mapa de interfaces ROS 2](https://github.com/rdinizcal/bsn2/blob/6dc0b4eaa9eae05efef04734ff92f0ea86a4c54f/features/steps/utils/interface_map.py#L25-L32) |
| 5.4 Reconstrução das Transformações de Migração e Implementação em ROS 2 | A fonte indicada é `data-persistance-testing` em `83e3946`, pai de `metrics`. T1 aparece no ciclo de vida de `RosComponent`, `LifecycleManager` e os callbacks de Sensor e CentralHub. T2 aparece nos endpoints do monitor e no código de supervisão com a falha de execução descrita acima. T3 aparece na delegação de Sensor para `DataProcessor` e `RiskManager` e no hub em `SensorDataHandler`, `DataFusionEngine` e `PublisherManager`. A inspeção de código sustenta a reconstrução das responsabilidades. [Seção 5.4](https://github.com/gabrielbfranca/monografiaTg-Gabriel/blob/f84581cb4d5c6a044b7aa9565e87b06602aa1142/tex/5_resultados.tex#L674-L815) · [Fontes e entidades das transformações](../integration/report.md#correspondência-com-as-transformações) |
| 5.5.1 Preparação dos testes e delimitação dos comportamentos | Coleta nativa e JUnit interno conferem com a amostra de seis cenários e treze casos descrita na seção. As montagens e fixtures têm as diferenças de preparação e captura registradas na auditoria. [Seção 5.5.1](https://github.com/gabrielbfranca/monografiaTg-Gabriel/blob/f84581cb4d5c6a044b7aa9565e87b06602aa1142/tex/5_resultados.tex#L834-L878) · [Coleta limpa](clean-collection/20261128T183644Z-b7b2224a/native/collect.log) |
| 5.5.2 Interpretação dos oráculos e correspondência entre as versões | BDD03, BDD04, BDD05 e BDD15 correspondem ao alcance descrito para os testes ROS 2 examinados. A tabela da monografia explicita que a condição de variação de BDD08 e a validação do estímulo de BDD09 se referem a oráculos revisados. O BDD08 de origem verifica presença e faixa, e o BDD09 verifica alguma coluna do termômetro preenchida e ausência do campo `patient_status`. [Seção 5.5.2](https://github.com/gabrielbfranca/monografiaTg-Gabriel/blob/f84581cb4d5c6a044b7aa9565e87b06602aa1142/tex/5_resultados.tex#L1016-L1051) · [Auditoria dos critérios](audit.md#critérios-da-amostra-e-alcance-das-asserções) |
| 5.5.3 Confronto das evidências de execução | Os treze PASS históricos de ROS 2 correspondem a três relatórios de Viana. BDD03–05 vêm da revalidação de 02/11, BDD08–09 da campanha de 25/10 e BDD15 de três dos seis casos da montagem de topologia de 25/10. A campanha anterior de BDD03, com falha no oxímetro, permanece identificável. Os relatórios novos e a reexecução de BDD03 são observações adicionais da versão integrada. [Seção 5.5.3](https://github.com/gabrielbfranca/monografiaTg-Gabriel/blob/f84581cb4d5c6a044b7aa9565e87b06602aa1142/tex/5_resultados.tex#L1109-L1184) · [JUnit histórico com a falha](https://github.com/richardjlv/bsn_traces/blob/bde8728ef9454a2e9d416bacd6e54279b392e2f6/campanhas_traces/ros2_20261025T133430Z_5iul_jhu/check_bsn/internal_junit/test_check_bsn.xml) · [JUnit histórico selecionado por cenário](tables/historical-bdd.csv) |
| 6.2 RQ2 — Preservação Comportamental | O alcance das afirmações deve acompanhar os oráculos e as evidências da tabela. Os resultados de BDD03 observam coincidências de valores, BDD15 observa topologia e os dados de BDD08 permitem observar variação posteriormente. A preservação entre plataformas depende também das fontes históricas do ROS 1 e da comparabilidade dos oráculos. [Seção 6.2](https://github.com/gabrielbfranca/monografiaTg-Gabriel/blob/f84581cb4d5c6a044b7aa9565e87b06602aa1142/tex/6_avaliacao.tex#L49-L100) |
| 6.3 RQ3 — Caracterização das Transformações de Migração | A tabela ROS 2 de WMC e CC máx. coincide com as 14 classes nas tabelas de `metrics`. As fontes de medição conferem com `data-persistance-testing` nos 54 arquivos do escopo estático. [Seção 6.3](https://github.com/gabrielbfranca/monografiaTg-Gabriel/blob/f84581cb4d5c6a044b7aa9565e87b06602aa1142/tex/6_avaliacao.tex#L224-L315) · [Conferência por classe](tables/wmc.csv) |

A campanha histórica de cobertura da §6.2 é `run_20261001T210002Z_6u7cg27x`, preservada em `bsn_traces`. Os números ROS 2 da monografia conferem com os campos dos relatórios nativos dessa campanha. Usar o denominador e o manifesto de cada época preserva a distinção entre os protocolos. [Tabela da monografia](https://github.com/gabrielbfranca/monografiaTg-Gabriel/blob/f84581cb4d5c6a044b7aa9565e87b06602aa1142/tex/6_avaliacao.tex#L160-L207) · [Manifesto de Viana](https://github.com/richardjlv/bsn_traces/blob/bde8728ef9454a2e9d416bacd6e54279b392e2f6/cobertura_geral/ros2/relatorios/manifest.json) · [Tabela histórica derivada](tables/historical-coverage.csv)

| Recorte histórico de Viana | Linhas | Ramos | JSON histórico |
| --- | ---: | ---: | --- |
| Pacotes | 2.549 / 3.147 · 81,00% | 596 / 888 · 67,12% | [JSON](https://github.com/richardjlv/bsn_traces/blob/bde8728ef9454a2e9d416bacd6e54279b392e2f6/cobertura_geral/ros2/relatorios/packages/coverage_production.json) |
| BDD | 2.368 / 3.147 · 75,25% | 530 / 888 · 59,68% | [JSON](https://github.com/richardjlv/bsn_traces/blob/bde8728ef9454a2e9d416bacd6e54279b392e2f6/cobertura_geral/ros2/relatorios/bdd/coverage_production.json) |
| União | 2.724 / 3.147 · 86,56% | 674 / 888 · 75,90% | [JSON](https://github.com/richardjlv/bsn_traces/blob/bde8728ef9454a2e9d416bacd6e54279b392e2f6/cobertura_geral/ros2/relatorios/combined/coverage_production.json) |

O manifesto histórico original e a revalidação têm a mesma execução de origem. A revalidação ajustou a seleção de arquivos JUnit de pacotes. Nos relatórios históricos, os hashes do código e as fases da campanha são a referência quando o commit de execução ou a versão do pytest ficam indeterminados. A revalidação de `check_bsn` registrou o SHA `8651dc845f9a9aebb4148bc6b6a43ab2a10416de` em `git_head.txt` dentro do arquivo preservado. [Manifesto revalidado](https://github.com/richardjlv/bsn_traces/blob/bde8728ef9454a2e9d416bacd6e54279b392e2f6/cobertura_geral/ros2/relatorios/manifest_revalidated.json) · [Arquivo da revalidação de check_bsn](https://github.com/richardjlv/bsn_traces/blob/bde8728ef9454a2e9d416bacd6e54279b392e2f6/diagnosticos/revalidacao_features_2026-11-02/ros2_20261102T010219Z_ftsgif7l.tar.gz)

### WMC e complexidade ciclomática

Os hashes dos 54 arquivos de entrada de Lizard 1.26.0 conferem em `e06541e` (`metrics`) e `83e3946` (`data-persistance-testing`). A integração mudou sete módulos do escopo estático, em `adaptation` e `system_monitor`. Os arquivos que contêm as 14 classes da tabela da monografia mantiveram seus hashes em `6dc0b4e`. Foram conferidos os valores armazenados e a associação entre `methods.csv` e o campo `CCN` da saída nativa por arquivo e linha de início. A medição original permanece arquivada. [Metadados de origem](https://github.com/rdinizcal/bsn2/blob/e06541e63788439303ec6e5aa3ed03178f06dda4/reports/class_modularity/metadata.json) · [Comparação das fontes](structural-sources.json) · [14 classes e registros Lizard](tables/wmc.csv)

| Transformação | Classes e par WMC / CC máx. |
| --- | --- |
| T1 | RosComponent 8/2, LifecycleManager 57/7, BatteryManager 17/8 |
| T2 | SystemMonitor 33/8 |
| T3, sensor | Sensor 29/7, DataProcessor 18/6, RiskManager 13/4, RiskEvaluator 25/7, ConfigManager 3/1, PublisherManager 5/2 |
| T3, hub | CentralHub 31/7, SensorDataHandler 10/7, DataFusionEngine 22/13, PublisherManager 6/3 |

WMC agrega o CC dos métodos declarados pela classe. CC máx. indica seu maior CC. As ferramentas e o escopo de fontes dessa análise estão registrados no branch `metrics`. [CC nativo em CSV](https://github.com/rdinizcal/bsn2/blob/e06541e63788439303ec6e5aa3ed03178f06dda4/reports/class_modularity/lizard-native.csv) · [Métodos e linhas](https://github.com/rdinizcal/bsn2/blob/e06541e63788439303ec6e5aa3ed03178f06dda4/reports/class_modularity/methods.csv) · [Classes consolidadas](https://github.com/rdinizcal/bsn2/blob/e06541e63788439303ec6e5aa3ed03178f06dda4/reports/class_modularity/classes.csv)

### Evidências exploratórias arquivadas

Os ensaios anteriores com oráculos revisados e condições de adaptação distintas continuam no arquivo original, com seus resultados positivos, negativos e inconclusivos. A investigação de Feature Location está no branch local `metrics-bdd-feature-location`, em `4f0a148a2ab37c7ee281f53f672ab6bd146a3d23`, sob `reports/feature_location/`. A trilha desse branch é exploratória e a §5.3 da monografia permanece baseada em análise retrospectiva. [Resultados exploratórios](../summary/report.md#ensaios-exploratórios-arquivados) · [Cobertura exploratória](../coverage/report.md) · [Mudanças nos oráculos exploratórios](../oracle_analysis/revisions.md)
