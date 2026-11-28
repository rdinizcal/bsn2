# Primeira execução com os oráculos revisados

O pytest interno registrou 12 PASS e um FAIL em BDD05. O FAIL ocorreu no Given, antes da interrupção do hub. A janela positiva de 3 s registrou 18 mensagens do hub e nenhuma leitura do oxímetro no assinante do teste. O log do sensor registra transmissão nesse intervalo. A ausência de estímulo observado torna o caso inconclusivo. [JUnit de BDD05](native/BDD05/inner/junit.xml) · [Observações](native/BDD05/inner/observations.jsonl) · [Log do launch](native/BDD05/launch.log#L11671) · [Resultados por caso](derived/junit/cases.csv)

| Cenário | Resultado nativo | Observação |
|---|---|---|
| BDD03 | 6 PASS | Os pares de leitura e a defasagem dos cabeçalhos estão em `reading_matches`. [JUnit](native/BDD03/inner/junit.xml) · [Capturas](native/BDD03/inner/observations.jsonl) |
| BDD04 | 1 PASS | 23 pares de valor e risco alto na amostra do oxímetro. [JUnit](native/BDD04/inner/junit.xml) · [Capturas](native/BDD04/inner/observations.jsonl) |
| BDD05 | 1 FAIL | Inconclusivo por falta de leitura observada no controle positivo. [JUnit](native/BDD05/inner/junit.xml) |
| BDD08 | 1 PASS | 11 transições correspondentes do campo de temperatura e 23 estados de saúde distintos entre as 64 mensagens do hub elegíveis. O estado agrega os riscos de vários sensores. [JUnit](native/BDD08/inner/junit.xml) · [Capturas](native/BDD08/inner/observations.jsonl) |
| BDD09 | 1 PASS | Cinco leituras do termômetro e zero saídas do hub na janela de 5 s após a interrupção. [JUnit](native/BDD09/inner/junit.xml) · [Capturas](native/BDD09/inner/observations.jsonl) |
| BDD15 | 3 PASS | Os três canais são anunciados pelos dois endpoints exigidos. [JUnit](native/BDD15/inner/junit.xml) · [Grafo](native/BDD15/inner/observations.jsonl) |

As observações de BDD04 e BDD08 são contagens derivadas de `high_risk_matches.pairs`, `health_status_matches.pairs` e `distinct_patient_status`, com as mensagens tipadas preservadas junto delas. [Manifesto](manifest.json) · [Hashes](sha256.json)
