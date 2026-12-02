# CP7.3 y CP8.1 — Control de sistemas MIMO (Bristol y desacopladores)

## Contenido
| Carpeta / archivo | Descripción |
|---|---|
| `informe/informe_CP7_CP8.pdf` | Informe en formato IEEE (fuente LaTeX: `informe_CP7_CP8.tex`) |
| `matlab/CP7_3.m` | Script del ejercicio CP7.3 (incisos a–s y pregunta final) |
| `matlab/CP8_1.m` | Script del ejercicio CP8.1 (incisos a–e) |
| `matlab/CP8_2.m` | Script del ejercicio CP8.2 (incisos a–n, en los dos puntos de operación) |
| `guia/codigo_explicado.pdf` | Explicación línea por línea de todos los archivos `.m` |
| `guia/guia_estudio.pdf` | Guía de estudio: explicación del código y de la resolución de CP7.3, CP8.1 y CP8.2 |
| `matlab/construir_modelos.m` | Genera los modelos Simulink `.slx` por código |
| `matlab/*.m` (resto) | Funciones auxiliares: RGA, diseño PI, desacopladores, simulación, métricas, gráficos |
| `informe/python/` | Scripts Python (python-control) que replican los cálculos y generan las figuras del PDF |

## Uso en MATLAB
1. Abrir la carpeta `matlab/` en MATLAB.
2. Ejecutar una vez `construir_modelos`, que crea:
   - `CP7_3_planta_tanque.slx`: diagrama en bloques de la planta del tanque (inciso a).
   - `CP8_2_planta_tanque.slx`: diagrama en bloques del tanque cerrado (CP8.2 a).
   - `CP7_3_lazo_MIMO.slx`, `CP8_1_lazo_MIMO.slx` y `CP8_2_lazo_MIMO.slx`: lazo MIMO 2x2 con PI, desacopladores e interacción conmutable (`kint`).
3. Ejecutar `CP7_3`, `CP8_1` y `CP8_2`.
4. Opcional: `exportar_diagramas` guarda una imagen PNG de cada modelo Simulink en `matlab/figuras/`. Cada script:
   - muestra en consola las ganancias, Λ, controladores, desacopladores, FT en lazo cerrado, polos e índices (Mp, ts, acople);
   - simula cada caso con LTI (`lsim`) y con Simulink, superpone ambas respuestas y reporta la diferencia máxima entre ellas;
   - guarda las figuras en `matlab/figuras/`.

Requiere Control System Toolbox. Sin Simulink, los scripts usan solo la simulación LTI. La parte LTI también corre en GNU Octave con el paquete `control`.

## Resultados principales
- **CP7.3**: Λ = [1/6 5/6; 5/6 1/6], por lo que el acople es M2→H y M1→T3 (el lazo de T3 es de acción inversa y lleva Kp < 0). Controladores por módulo óptimo (método del curso): Kc = 10 y −0,4. Con interacción, Mp sube de 4,32 % a 12,5 %. Los desacopladores (D12 = −1, D21 = 0,2) eliminan la interacción y los PI rediseñados recuperan Mp = 4,32 %. Con el acople contrario, el sistema con interacción es inestable (polos 0,338 ± j1,671). En general, el sistema es estable solo si λ > 1/3. El acople F1→H es el adecuado si 30 < T3o < 45 °C.
- **CP8.1**: Λ = [−15 16; 16 −15], por lo que el acople es U2→Y1 y U1→Y2. Con el acople contrario, el sistema con interacción es inestable (polo +0,066). Con el de Bristol es estable pero lento (polo −0,064). Con desacopladores (D12 = −5/4, D21 = −3/4) la planta vista por cada controlador es 0,25/(s+1), y el PI rediseñado C = 8(s+1)/s logra τ = 0,5 s.
- **CP8.2**: λ11 = (T3o − T2)/(T1 − T2), que depende solo de T3o. En b) (T3o = 60 °C) el acople es M1→F3 y M2→T3; en c) (T3o = 40 °C) es M2→F3 y M1→T3. En ambos λ = 2/3: con interacción el sistema es estable (Mp 24 %). El acople contrario tiene λ = 1/3, justo en el límite, y oscila sin amortiguarse (polos ±j1,414). Con desacopladores y rediseño por módulo óptimo se obtiene Mp = 4,32 %.
