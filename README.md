# Plataforma de Stewart: cinemática, dinâmica (Euler-Lagrange com λ) e controle no Simulink

Este repositório é a parte da **plataforma de Stewart** do projeto de robótica (Plano de Atualização v2).

## Como rodar (MATLAB + Simulink)

Na pasta `codigo`, rode **um comando só**:

```matlab
app_stewart_dinamica
```

Abre uma interface (ajustada à resolução da tela) com tudo por botões, na ordem da apresentação:

| passo | botão | o que faz |
|---|---|---|
| 1 | lista **Movimentação** | escolhe plano inclinado, elipsoide ou superfície qualquer |
| 2 | **Controlador** | tempo de assentamento, critério 2 % / 5 % e ζ → ganhos automáticos |
| a | **Espaço de trabalho** | workspace calculado antes da trajetória, com a trajetória por cima |
| b | **Abrir o modelo no Simulink** | cria/atualiza e abre `stewart_EL.slx` |
| c | **SIMULAR** | roda o Simulink; o Mechanics Explorer mostra a plataforma 3D percorrendo a trajetória na superfície e as abas de gráficos são preenchidas |
| d | **Ver o movimento de novo** | roda o Simulink outra vez para rever o movimento |
| e | **Gráficos do relatório** | janela completa com cada perna separada |
| f | **Abrir scope** / **Abrir todos os scopes** | scopes do próprio Simulink |
| | **Rodar testes** / **Ajuda** | verificações numéricas / roteiro do que falar em cada passo |

A tela principal tem **só os botões** (painel de atalhos). O espaço de trabalho, os gráficos do relatório e
a ajuda abrem em janelas próprias, e a plataforma **só aparece dentro do Simulink** (Mechanics Explorer).
Depois de simular, `res`, `tr` e `par` ficam no Workspace do MATLAB.

### Em qualquer computador

* **Sistema:** Windows, macOS, Linux e MATLAB Online. Os caminhos usam `fullfile`, os nomes de arquivo não
  têm acento nem espaço, e cada chamada usa exatamente o mesmo nome do arquivo (Linux e Mac diferenciam
  maiúsculas de minúsculas).
* **Tela:** `stewart_figura()` lê o monitor principal (com vários monitores, usa o principal). A janela do app
  ocupa no máximo 94 % × 88 % da tela, centralizada. Alturas de botões e fontes são recalculadas sempre que
  a janela muda de tamanho, e a coluna de botões ganha barra de rolagem se mesmo assim não couber. As
  janelas de gráficos ficam em no máximo 70 % × 75 % da tela, com fonte proporcional.
* **Escala de exibição** (125 %, 150 %, Retina): o MATLAB informa pixels lógicos, então tudo fica
  proporcional.
* **Versão do MATLAB:** R2018b ou mais nova (a barra de rolagem aparece a partir da R2020b). Se o
  `stewart_EL.slx` tiver sido salvo numa versão mais nova que a do PC e não abrir, o app o recria
  sozinho a partir do código.
* **Sem Simulink:** o app desmarca "Usar Simulink" e roda as mesmas funções dos blocos fora dele.

### O arquivo do Simulink (`stewart_EL.slx`)

* Se `codigo/stewart_EL.slx` **existe**, o app só **abre** esse arquivo (botão c) e simula com ele. Ele não é
  gerado de novo.
* Se ele **não existe**, o app o cria uma vez, a partir do código de `blocos/`.
* O botão **Recriar modelo Simulink a partir do código** monta o modelo de novo. Ele pede confirmação
  porque apaga mudanças feitas à mão no `.slx`.

Depois de conferir que o modelo roda bem no seu MATLAB, envie o `stewart_EL.slx` para o repositório
(pasta `codigo/`). A partir daí ele é o arquivo oficial e é sempre aberto como está.

### Modelo Simulink (diagrama do quadro, aula de 11/11)

```
Clock → Planejamento de Trajetória → Cinemática Inversa → Controlador (torque calculado)
   → Dinâmica Euler-Lagrange [M Jφᵀ; Jφ 0][q̈; λ] = [τ−H1−H2−D−G; −J̇φq̇]
   → ∫ (q̈ → q̇, CI q̇₀) → ∫ (q̇ → q, CI q₀) ─┐
        ↑______________ realimentação q, q̇ ┘

linha de baixo:  L̇ medido → Cinemática Direta (Ẋ = J⁻¹L̇) → ∫ → pose      (scope Pose ref × cin. direta)
                 X, Ẋ, Ẍ desejados → Dinâmica Inversa → F calculada        (scope Forças controlador × calculada)
```

Assim as **quatro** contas pedidas ficam em blocos do Simulink: cinemática inversa, cinemática direta,
dinâmica direta e dinâmica inversa.

O **movimento é mostrado só pelo Simulink**: o subsistema **Plataforma 3D (Simscape)** monta a
plataforma em **Simscape Multibody** (base, disco, ferramenta, cilindro, haste e juntas de cada perna) e,
junto dela, a **superfície da tarefa** (plano inclinado, elipsoide ou superfície qualquer, verde
translúcida) e a **trajetória desejada** (fita escura colada na superfície). As juntas são movidas pelo `q`
que sai dos integradores; ao apertar **Run**, o **Mechanics Explorer** abre e mostra a ponta vermelha da
ferramenta percorrendo a fita, com o disco inclinando para seguir a normal. Na ponta aparece o **referencial da
ferramenta**: x = tangente (vermelho), y = z × x (verde), z = normal (azul); na base, o referencial fixo {0}. O botão de replay dele repete o
movimento. É só visual: a dinâmica continua sendo a de Euler-Lagrange. O app é só um painel de atalhos.

O modelo também roda **sozinho**, direto no Simulink: o `InitFcn` (`stewart_init_modelo.m`) coloca `par`,
`q0` e `qd0` no Workspace se faltarem e gera os arquivos 3D da superfície escolhida em `par.traj`. Para
trocar a superfície sem o app:

```matlab
par = parametros_stewart(); par.traj = stewart_param_trajetoria('elipsoide', par);   % depois: Run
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
`stewart_codigo_blocos.m` monta o texto de cada bloco, e `stewart_preparar_modelo.m` coloca esse
texto no modelo.

O modelo tem scopes para pernas, velocidade e aceleração das pernas (referência × obtido), erro, forças (controlador × calculada), pose
(referência × cinemática direta), λ e Φ. Os sinais também são
gravados no workspace (`sl_q`, `sl_F`, `sl_termos`, …).

Para montar o modelo de novo a partir do código, use o botão **Recriar modelo** do app.

Organização do diagrama: a cadeia principal fica numa linha só. A realimentação de `q` e `q̇` usa blocos
Goto/From (`[q]`, `[dq]`), os scopes ficam na linha de baixo, e os termos da dinâmica, as restrições Φ e a
gravação no workspace ficam no subsistema **Registro e Análise**.

As janelas são dimensionadas pela resolução do monitor (no máximo 70 % × 75 % da tela). Os gráficos de
cada superfície ficam em **uma janela com abas**.

### Sem Simulink

Se o MATLAB não tiver Simulink, o app desmarca **Usar Simulink** sozinho. As **mesmas funções dos blocos** (`blocos/`) passam a
ser chamadas por `simular_sem_simulink` (dentro de `stewart_executar.m`; RK4 de passo fixo, equivalente ao solver `ode4`), sem
nenhuma conta duplicada. Também roda no GNU Octave.

### Testes numéricos

```matlab
addpath('testes'); testar_stewart   % cinemática, restrições, dinâmica, energia, ganhos, STL
                                   % e, no fim, o texto exato de cada bloco do Simulink ligado como no modelo
```

## Arquivos (`codigo/`)

Há uma única implementação de cada conta, em `blocos/`, e é ela que roda dentro do Simulink. Os arquivos
da pasta principal só preparam os dados, montam o modelo e desenham.

**Contas (dentro do Simulink): `blocos/`**

| arquivo | conteúdo |
|---|---|
| `bloco_planejamento.m` | trajetória: lei de movimento (`bl_lei_temporal.m`: cúbica, quíntica (padrão), 7ª ordem, parábola–reta–parábola) + pose sobre a superfície com derivadas analíticas (`bl_pose_superficie.m`) |
| `bloco_cinematica_inversa.m` → `bl_ci.m` | `L`, `L̇`, `L̈` e Jacobiano `J` |
| `bloco_cinematica_direta.m` | cinemática direta diferencial `Ẋ = J⁻¹ L̇` (integrada no Simulink) |
| `bl_juntas.m` | ângulos das juntas U e S e distância entre pernas (espaço de trabalho) |
| `bloco_controlador.m` | torque computado com PD no erro da pose do disco (PDF 7.2) |
| `bloco_singularidade.m` | menor valor singular / condição do Jacobiano escalado e cos θ (PDF 6.3) |
| `bloco_dinamica_EL.m` | dinâmica direta: `[M Jφᵀ; Jφ 0][q̈; λ] = b` |
| `bloco_dinamica_inversa.m` → `bl_dinamica_inversa.m` | `F` e `λ` na trajetória desejada, separados por termo |
| `bloco_pernas_3d.m` | ângulos de cada perna para o desenho 3D no Simscape |
| `bloco_termos.m`, `bloco_restricoes.m` | termos inercial/centrífugo/Coriolis/gravitacional e resíduos de fechamento `Φ`, `Jφq̇`, `Jφq̈ + J̇φq̇` |
| `bl_rotacao.m`, `bl_restricoes.m`, `bl_modelo.m` | `R`, `E`, `E_b`; **6 restrições** `Φ_i`, `Jφ`, `J̇φq̇`; `M`, `H1`, `H2`, `D`, `G` |

**Preparação, modelo e figuras: pasta principal**

| arquivo | conteúdo |
|---|---|
| `app_stewart_dinamica.m` | **interface com botões** (comece por aqui); dentro dele também o espaço de trabalho e os gráficos do relatório |
| `stewart_executar.m` | trajetória + simulação de uma superfície; leitura dos sinais do Simulink; mesma malha sem Simulink (RK4) |
| `gerar_figuras_matlab.m` | roda no Simulink as simulações do relatório (3 superfícies, carga de 0,4 kg, 4 leis) e salva as figuras `*-matlab.png` e o diagrama em `docs/relatorio/Figuras`, para comparar com as do Octave |
| `stewart_preparar_modelo.m` | abre o `.slx` existente (ou cria); dentro dele a montagem do modelo e a plataforma 3D em Simscape (com os referenciais) |
| `parametros_stewart.m` | geometria (ancoragens), massas, cursos e ganhos automáticos (2 % / 5 %) |
| `stewart_param_trajetoria.m` | parâmetros constantes da superfície e da trajetória |
| `stewart_trajetoria.m` | amostra a trajetória do bloco de planejamento (workspace, cursos e gráficos) |
| `stewart_codigo_blocos.m` | monta o texto de cada bloco do Simulink a partir de `blocos/` |
| `stewart_vis_stl.m` / `stewart_init_modelo.m` | arquivos 3D (STL) da superfície e da trajetória / `InitFcn` do modelo (Run direto no Simulink) |
| `stewart_figura.m` | janelas ajustadas à resolução do monitor |
| `testes/testar_stewart.m` | todas as verificações numéricas |

A dedução completa, pronta para o relatório, está em [`docs/deducao_stewart.md`](docs/deducao_stewart.md).
