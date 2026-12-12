# Resultados quantitativos (gerado por analise/analisar.py)

Execuções: quadrado_ruido0_dec1, reta_ruido0_dec1, reta_ruido1_dec1

## Verificação da odometria contra o ground truth

| Execução | Distância (m) | e_pos final (m) | e_pos máx (m) | e_pos RMS (m) | e_θ final (°) | e_θ máx (°) |
|---|---|---|---|---|---|---|
| reta_ruido0_dec1 | 1.00 | 0.2978 | 0.2978 | 0.1788 | 31.57 | 31.57 |
| reta_ruido1_dec1 | 1.00 | 0.2822 | 0.2822 | 0.1722 | 30.03 | 30.18 |
| quadrado_ruido0_dec1 | 3.95 | 0.2559 | 0.6891 | 0.4443 | 84.55 | 84.62 |

![Erro reta](figuras/erro_reta.png)

![Erro quadrado](figuras/erro_quadrado.png)

## Pontos dos sonares no referencial odom: cone e deriva

Erro de cada ponto decomposto em: **cone** (ponto no eixo do sonar com a pose real × ponto realmente detectado, inclui o ruído do sensor) e **deriva** (ponto com a pose da odometria × ponto no eixo com a pose real).

| Execução | Nº leituras | cone médio (m) | cone p95 (m) | deriva média (m) | deriva máx (m) | erro total médio (m) | erro total p95 (m) |
|---|---|---|---|---|---|---|---|
| reta_ruido0_dec1 | 812 | 0.027 | 0.113 | 0.277 | 0.672 | 0.294 | 0.663 |
| reta_ruido1_dec1 | 812 | 0.027 | 0.114 | 0.262 | 0.640 | 0.280 | 0.606 |
| quadrado_ruido0_dec1 | 3216 | 0.025 | 0.129 | 0.646 | 2.154 | 0.642 | 1.371 |

![Mapa reta](figuras/mapa_reta.png)

![Mapa quadrado](figuras/mapa_quadrado.png)

