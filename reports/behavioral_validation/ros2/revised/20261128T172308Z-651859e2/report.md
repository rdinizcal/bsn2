# Repetição de BDD05 e BDD09 com descoberta DDS registrada

Os dois casos passaram no JUnit interno, sem cobertura, em domínios distintos. Cada teste usou um único assinante tipado para verificar a saída antes de interromper o hub e observar a segunda janela após o `SIGKILL`. A prontidão por DDS precedeu a janela cronometrada. [Manifesto](manifest.json) · [Resultados](derived/junit/cases.csv) · [Hashes](sha256.json)

| Cenário | Antes da perda do hub, em 3 s | Após o término do processo | Evidência |
|---|---|---|---|
| BDD05 | 4 leituras do oxímetro e 20 saídas do hub | 12 leituras e zero saídas em 12 s | [JUnit](native/BDD05/inner/junit.xml) · [Observações](native/BDD05/inner/observations.jsonl) |
| BDD09 | 3 leituras do termômetro e 18 saídas do hub | 6 leituras e zero saídas em 5 s | [JUnit](native/BDD09/inner/junit.xml) · [Observações](native/BDD09/inner/observations.jsonl) |

As contagens vêm de `typed_capture.eligible_counts`. `hub_exit` registra a confirmação do término pelo PID. Os registros de descoberta ainda mostram os endpoints do hub logo depois do sinal. A entrada no grafo pode sobreviver temporariamente ao processo. Em BDD05, os dois endpoints descobertos antes da perda pertencem ao mesmo nó quando seus nomes ficam disponíveis. A criação de publishers ocorre na construção do gerenciador e no callback de configuração. [Criação inicial](https://github.com/rdinizcal/bsn2/blob/4efc19bf1f8ba2c331e0457e469bb1f54af4b36b/shared_components/shared_components/core/publisher_manager_base.py#L20-L48) · [Configuração do hub](https://github.com/rdinizcal/bsn2/blob/4efc19bf1f8ba2c331e0457e469bb1f54af4b36b/central_hub/central_hub/central_hub.py#L83-L95)
