# Referência comportamental ROS 2

O pytest interno registrou 13 aprovações nos seis cenários selecionados. Este resultado mede os predicados originais de `unit_tests` executados sobre a integração `metrics-bdd`, com o harness de coleta do commit `9c7a955a287320a49717a63f4093c5284e528f67`. A coleta nativa identificou 51 casos BDD no pacote, dos quais 38 ficaram fora desta execução. [Casos e caminhos JUnit](derived/junit/cases.csv) · [Coleta](native/collect.log) · [Manifesto](manifest.json) · [Hashes](sha256.json)

| Cenário | Casos | Evidência primária |
|---|---:|---|
| BDD03 | 6 PASS | [JUnit](native/BDD03/inner/junit.xml) · [Observações](native/BDD03/inner/observations.jsonl) |
| BDD04 | 1 PASS | [JUnit](native/BDD04/inner/junit.xml) · [Observações](native/BDD04/inner/observations.jsonl) |
| BDD05 | 1 PASS | [JUnit](native/BDD05/inner/junit.xml) · [Observações](native/BDD05/inner/observations.jsonl) |
| BDD08 | 1 PASS | [JUnit](native/BDD08/inner/junit.xml) · [Observações](native/BDD08/inner/observations.jsonl) |
| BDD09 | 1 PASS | [JUnit](native/BDD09/inner/junit.xml) · [Observações](native/BDD09/inner/observations.jsonl) |
| BDD15 | 3 PASS | [JUnit](native/BDD15/inner/junit.xml) · [Consultas de grafo](native/BDD15/inner/observations.jsonl) |

Em BDD03 houve capturas de ECG e DBP que terminaram antes dos 12 s nominais. O resultado JUnit é PASS pelos critérios originais e a interpretação dessas duas janelas é inconclusiva. Os registros `csv_capture` preservam a duração por subprocesso, as linhas usadas e stderr. Em BDD05 e BDD09, `hub_exit` confirma a morte do hub, e `csv_capture` registra respectivamente 11 leituras do oxímetro e 4 do termômetro, com zero linhas aceitas da saída do hub nos dois casos. Em BDD08 houve 63 estados capturados, 22 distintos após interpretação numérica. A distinção foi calculada da lista original `assertion_input.topic_data["/target_system_data"].patient_status`.

O log registra `TypeError` em `SystemMonitor.check_heartbeats`, apesar de o grafo ainda anunciar o nó. BDD15 confirma as inscrições nos três canais no grafo da montagem. A associação entre o erro e a ausência de registros exige evidência adicional de entrega. [Falha registrada no executor](native/BDD03/launch.log#L707) · [Resultado topológico](native/BDD15/inner/junit.xml)
