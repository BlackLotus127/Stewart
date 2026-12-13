# Plataforma de Stewart: cinemática, dinâmica (Euler-Lagrange com λ) e controle no Simulink

Este repositório é a parte da **plataforma de Stewart** do projeto de robótica (Plano de Atualização v2).

## Como rodar (MATLAB + Simulink)

Na pasta `codigo`:

```matlab
rodar_stewart
```

No topo do script você escolhe a superfície (`'plano'`, `'elipsoide'`, `'livre'` ou `'todas'`), o tempo
de assentamento e o critério (2 % ou 5 %). O script executa, nesta ordem:

1. o **desenho simples** da plataforma (base, disco, cilindro e haste de cada perna);
2. o **espaço de trabalho**, antes da trajetória;
3. a **trajetória** sobre a superfície, com o referencial da ferramenta (tangente, normal e produto vetorial);
4. o modelo Simulink **`stewart_EL.slx`**, criado automaticamente por `criar_modelo_simulink_stewart.m`;
5. os gráficos do relatório e a animação.

### Modelo Simulink (diagrama do quadro, aula de 11/11)

```
Clock → Planejamento de Trajetória → Cinemática Inversa → Controlador (torque calculado)
   → Dinâmica Euler-Lagrange [M Jφᵀ; Jφ 0][q̈; λ] = [τ−H1−H2−D−G; −J̇φq̇]
   → ∫ (q̈ → q̇, CI q̇₀) → ∫ (q̇ → q, CI q₀) ─┐
        ↑______________ realimentação q, q̇ ┘
```

**Todas as contas ficam dentro do Simulink.** Cada bloco MATLAB Function contém o código completo das
suas equações: o bloco principal e as funções auxiliares, copiadas como funções locais. Os blocos não
chamam arquivos externos. Do MATLAB vêm apenas:

* `par`: parâmetros **constantes** (geometria, massas, ganhos já calculados e parâmetros da superfície),
  lidos pelos blocos como *Parameter*;
* `q0` e `qd0`: condições iniciais dos integradores.

A trajetória não é mais lida de uma tabela. O bloco **Planejamento de Trajetória** recebe o tempo do
`Clock` e calcula `X`, `Ẋ` e `Ẍ` a cada passo.

O código dos blocos fica em `codigo/blocos/`: `bloco_*.m` são os blocos e `bl_*.m` as funções auxiliares.
`stewart_codigo_blocos.m` monta o texto de cada bloco, e `criar_modelo_simulink_stewart.m` coloca esse
texto no modelo.

O modelo tem scopes para pernas (referência × obtido), erro, forças, pose, λ e Φ. Os sinais também são
gravados no workspace (`sl_q`, `sl_F`, `sl_termos`, …).

O `rodar_stewart` recria o modelo sozinho quando o gerador ou algum arquivo de `blocos/` é mais novo que o
`.slx`. Para forçar, rode `criar_modelo_simulink_stewart`.

Organização do diagrama: a cadeia principal fica numa linha só. A realimentação de `q` e `q̇` usa blocos
Goto/From (`[q]`, `[dq]`), os scopes ficam na linha de baixo, e os termos da dinâmica, as restrições Φ e a
gravação no workspace ficam no subsistema **Registro e Análise**.

As janelas são dimensionadas pela resolução do monitor (no máximo 70 % × 75 % da tela). Os gráficos de
cada superfície ficam em **uma janela com abas**.

### Sem Simulink

Coloque `usar_simulink = false` em `rodar_stewart.m`. A mesma cadeia passa a rodar em MATLAB puro
(`stewart_simular.m`, RK4 de passo fixo, equivalente ao solver `ode4`). Também roda no GNU Octave.

### Testes numéricos

```matlab
addpath('testes'); testar_stewart          % cinemática, restrições, dinâmica, energia, ganhos
addpath('testes'); testar_ponte_simulink   % roda o texto exato dos blocos e compara com a biblioteca independente
```

## Arquivos (`codigo/`)

| arquivo | conteúdo |
|---|---|
| `parametros_stewart.m` | geometria, massas, cursos, Baumgarte e ganhos |
| `stewart_geometria.m` | ancoragens `B_i` e `P_i` (pernas alinhadas) |
| `stewart_rotacao.m` | `R`, `E`, `E_b` e derivadas (Euler ZYX) |
| `stewart_cinematica_inversa.m` | `L`, `L̇`, `L̈` e Jacobiano `J` |
| `stewart_cinematica_direta.m` | Newton-Raphson nas 6 equações de fechamento |
| `stewart_restricoes.m` | **6 restrições** `Φ_i`, `Jφ` e `J̇φ q̇` |
| `stewart_modelo_dinamico.m` | `M`, `H1` (centrífugo), `H2` (Coriolis), `D` e `G` |
| `stewart_dinamica_direta.m` | sistema aumentado `[M Jφᵀ; Jφ 0]` → `q̈`, `λ` |
| `stewart_dinamica_inversa.m` | `F` e `λ`, com a força separada por termo |
| `stewart_controlador.m` / `stewart_ganhos.m` | torque calculado e ganhos automáticos (2 % / 5 %) |
| `stewart_trajetoria.m` | amostra no MATLAB a mesma trajetória do bloco de planejamento (workspace, cursos e gráficos) |
| `stewart_workspace.m` | espaço de trabalho com fronteira e legenda |
| `stewart_desenhar.m` / `stewart_animar.m` | desenho simples e animação |
| `blocos/bloco_*.m`, `blocos/bl_*.m` | código que roda **dentro** dos blocos do Simulink |
| `stewart_codigo_blocos.m` | monta o texto autocontido de cada bloco |
| `stewart_param_trajetoria.m` / `stewart_superficie.m` | parâmetros constantes da trajetória / superfície para desenho |
| `criar_modelo_simulink_stewart.m` | gera `stewart_EL.slx` |
| `stewart_graficos.m` | figuras do relatório |

A dedução completa, pronta para o relatório, está em [`docs/deducao_stewart.md`](docs/deducao_stewart.md).
