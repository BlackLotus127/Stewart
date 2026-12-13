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
Trajetória (X, Ẋ, Ẍ) → Cinemática Inversa → Controlador (torque calculado)
   → Dinâmica Euler-Lagrange [M Jφᵀ; Jφ 0][q̈; λ] = [τ−H1−H2−D−G; −J̇φq̇]
   → ∫ (q̈ → q̇, CI q̇₀) → ∫ (q̇ → q, CI q₀) ─┐
        ↑______________ realimentação q, q̇ ┘
```

O modelo tem scopes para pernas (referência × obtido), erro, forças, pose, λ e Φ. Os sinais também
são gravados no workspace (`sl_q`, `sl_F`, `sl_termos`, …).

Para recriar o modelo depois de editar o gerador, rode `criar_modelo_simulink_stewart`.

### Sem Simulink

Coloque `usar_simulink = false` em `rodar_stewart.m`. A mesma cadeia passa a rodar em MATLAB puro
(`stewart_simular.m`, RK4 de passo fixo, equivalente ao solver `ode4`). Também roda no GNU Octave.

### Testes numéricos

```matlab
addpath('testes'); testar_stewart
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
| `stewart_trajetoria.m` | plano, elipsoide e superfície livre + referencial da ferramenta |
| `stewart_workspace.m` | espaço de trabalho com fronteira e legenda |
| `stewart_desenhar.m` / `stewart_animar.m` | desenho simples e animação |
| `criar_modelo_simulink_stewart.m` | gera `stewart_EL.slx` |
| `stewart_sl.m` | ponte entre os blocos MATLAB Function e o modelo |
| `stewart_graficos.m` | figuras do relatório |

A dedução completa, pronta para o relatório, está em [`docs/deducao_stewart.md`](docs/deducao_stewart.md).
