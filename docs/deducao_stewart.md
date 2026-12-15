# Plataforma de Stewart 6-UPS: cinemática e dinâmica por Euler-Lagrange com multiplicadores

Este documento traz a dedução que vai para o relatório (Plano v2, p. 2–3). Cada passo
aponta a função MATLAB que o implementa. A notação segue o quadro do professor das aulas
de 09/11 e 11/11: `q`, `Φ`, `Jφ`, `λ`, `Qext`, `Qdis`, `M`, `H1`, `H2`, `D` e `G`.

---

## 1. Geometria e referenciais (Cap. 2)

* `{0}`: referencial fixo, com origem no centro da base e `z` para cima. A gravidade é `g = [0 0 −9,81]ᵀ`.
* `{P}`: referencial do disco superior, com origem no centro (e centro de massa) do disco.
* Ancoragens (`parametros_stewart.m`):
  * base (juntas universais), em `{0}`: `B_i = r_b [cos a_Bi, sen a_Bi, 0]ᵀ`, com os pares centrados em 0°/120°/240° ± 20°;
  * disco (juntas esféricas), em `{P}`: `P_i = r_p [cos a_Pi, sen a_Pi, 0]ᵀ`, com os pares centrados em 60°/180°/300° ± 10°.
  * Cada perna liga a ancoragem da base à ancoragem **mais próxima** do disco, a do par vizinho.
    Com isso as pernas ficam pouco inclinadas (≈ 28° da vertical na pose de referência),
    alternam o sentido e não partem do centro do disco superior. Essa é a correção pedida no v2.
* Dados: `r_b = 0,40 m`, `r_p = 0,24 m`, curso `L ∈ [0,28; 0,72] m`, ferramenta `e = [0 0 0,06]ᵀ m` em `{P}`.
* Orientação: ângulos de Euler ZYX `η = [φ θ ψ]ᵀ`, com `R = R_z(ψ) R_y(θ) R_x(φ)` (`blocos/bl_rotacao.m`).

  Velocidade angular: `ω = E(η) η̇` em `{0}` e `ω_P = E_b(η) η̇` em `{P}`, com

  ```
  E  = [cψcθ  −sψ  0;  sψcθ  cψ  0;  −sθ  0  1]
  E_b = Rᵀ E = [1  0  −sθ;  0  cφ  sφcθ;  0  −sφ  cφcθ]
  ```

## 2. Cinemática inversa (bloco `Cinematica Inversa`, `blocos/bl_ci.m`)

Fechamento vetorial de cada perna `i = 1…6`:

```
s_i = p + R P_i − B_i ,      L_i = ‖s_i‖ ,      u_i = s_i / L_i
```

**Velocidade (Cap. 3).** Derivando `L_i² = s_iᵀ s_i`, com `r_i = R P_i`:

```
L̇_i = u_iᵀ (ṗ + ω × r_i)   ⇒   L̇ = J Ẋ ,   J(i,:) = [ u_iᵀ ,  (r_i × u_i)ᵀ E ]
```

**Aceleração.**

```
L_i L̈_i = ṡ_iᵀ ṡ_i + s_iᵀ s̈_i − L̇_i² ,   s̈_i = p̈ + ω̇ × r_i + ω × (ω × r_i) ,   ω̇ = E η̈ + Ė η̇
```

## 3. Cinemática direta (bloco `Cinematica Direta`, `blocos/bloco_cinematica_direta.m`)

Na cadeia fechada não existe fórmula fechada. Por isso se resolvem as 6 equações não lineares
`f_i(X) = ‖p + R(η) P_i − B_i‖ − L_i = 0` pelo método de Newton-Raphson, usando o Jacobiano
`J` da inversa:

```
X_{k+1} = X_k − J(X_k)⁻¹ f(X_k)
```

O passo é limitado para não saltar para outro modo de montagem. A estimativa inicial `X_0` (a
pose de referência, com o disco acima da base) escolhe a solução. Para a velocidade, `Ẋ = J⁻¹ L̇`.

## 4. Coordenadas generalizadas e restrições: **quais e quantas** (`blocos/bl_restricoes.m`)

Seguindo o método do quadro (cadeia fechada → coordenadas dependentes + multiplicadores):

```
q = [ x  y  z  φ  θ  ψ  L1  L2  L3  L4  L5  L6 ]ᵀ        (12 coordenadas)
```

**São 6 equações de restrição**, uma por perna, e cada uma fecha o laço base → perna → disco:

```
Φ_i(q) = ½ ( s_iᵀ s_i − L_i² ) = 0 ,    i = 1, …, 6
```

Graus de liberdade: `12 − 6 = 6`. Matriz das restrições (6 × 12):

```
Jφ(i,:) = [ s_iᵀ ,  (r_i × s_i)ᵀ E ,  −L_i e_iᵀ ]          Φ̇ = Jφ q̇ = 0
```

Derivando mais uma vez, como no quadro: `Φ̈ = Jφ q̈ + J̇φ q̇ = 0  ⇒  Jφ q̈ = −J̇φ q̇`, com

```
(J̇φ q̇)_i = ṡ_iᵀ ṡ_i + s_iᵀ [ (Ė η̇) × r_i + ω × (ω × r_i) ] − L̇_i²
```

## 5. Energias (`blocos/bl_modelo.m`)

Modelo de "figuras simples" (v2 p. 1):

* **disco superior** (com a ferramenta): cilindro maciço, `m_p = 4 kg`, `I_P = diag(m(3r²+h²)/12, idem, m r²/2)`;
* **haste móvel de cada atuador**: massa equivalente `m_a = 0,3 kg`, que translada ao longo da perna;
* hipóteses: rotação das pernas e peso das pernas desprezados, e CM do disco no seu centro.

```
Ec = ½ m_p ṗᵀṗ + ½ ω_Pᵀ I_P ω_P + Σ ½ m_a L̇_i²  =  ½ q̇ᵀ M(q) q̇
M(q) = blkdiag( m_p I₃ ,  E_bᵀ I_P E_b ,  m_a I₆ )

Ep = − m_p gᵀ p                              (energia potencial)
Ed = ½ μ Σ L̇_i²                              (dissipação: atrito viscoso)
```

## 6. Equação de Euler-Lagrange com multiplicadores

Conforme o quadro, com `L = Ec − Ep`:

```
Qext + Qdis + τ = d/dt(∂L/∂q̇) − ∂L/∂q + ∂Ed/∂q̇ + Jφᵀ λ
```

Desenvolvendo (como `∂Ep/∂q̇ = 0`):

```
Qext + τ = M q̈ + H1(q̇²) + H2(q̇_j q̇_k) + D(q̇) + G(q) + Jφᵀ λ
```

| termo | expressão | significado |
|---|---|---|
| `M q̈` | `M(q)` acima | inercial |
| `H1_i` | `Σ_j c_ijj q̇_j²` | centrífugo |
| `H2_i` | `Σ_{j≠k} c_ijk q̇_j q̇_k` | Coriolis |
| `D` | `[0₆ ; μ L̇]` | atrito viscoso (`∂Ed/∂q̇`) |
| `G` | `[−m_p g ; 0₃ ; 0₆]` | gravitacional (`∂Ep/∂q`) |
| `Jφᵀλ` | — | esforços de restrição (cadeia fechada) |
| `τ` | `[0₆ ; F]` | os atuadores agem só nas coordenadas `L_i` |

Símbolos de Christoffel: `c_ijk = ½ (∂M_ij/∂q_k + ∂M_ik/∂q_j − ∂M_jk/∂q_i)`. Só o bloco de rotação
de `M` depende de `q`, e apenas de `φ` e `θ`:

```
∂M_rot/∂φ = (∂E_b/∂φ)ᵀ I_P E_b + E_bᵀ I_P (∂E_b/∂φ)      (idem para θ;  ∂/∂ψ = 0)
```

## 7. Dinâmica direta: "fechar a cadeia" (bloco `Dinamica Euler-Lagrange`, `blocos/bloco_dinamica_EL.m`)

Juntando a equação de movimento e `Jφ q̈ = −J̇φ q̇`, obtém-se o sistema `A x = b` do quadro, de
dimensão 18 × 18 aqui:

```
[ M     Jφᵀ ] [ q̈ ]   [ τ − H1 − H2 − D − G + Qext ]
[ Jφ    0   ] [ λ  ] = [ −J̇φ q̇ − 2α Φ̇ − β² Φ        ]
```

Os termos `2αΦ̇ + β²Φ` (estabilização de Baumgarte, `α = β = 20`) só corrigem a deriva numérica
da integração. Com `α = β = 0`, o sistema é exatamente o do quadro. Em seguida vêm os dois
integradores do diagrama: `q̈ → ∫ → q̇ → ∫ → q`, com as condições iniciais `q̇₀` e `q₀`.

## 8. Dinâmica inversa (bloco `Dinamica Inversa (ref)`, `blocos/bl_dinamica_inversa.m`)

Dado um movimento compatível `(q, q̇, q̈)`, há 12 equações e 12 incógnitas (`F` e `λ`):

```
[ S   −Jφᵀ ] [ F ; λ ] = M q̈ + H1 + H2 + D + G − Qext ,       S = [0₆ ; I₆]
```

Como o sistema é linear no lado direito, a força de cada perna se separa em
`F = F_inercial + F_centrífugo + F_Coriolis + F_atrito + F_gravitacional`. Essa decomposição
é usada na análise dos termos pedida no v2.

**Verificação estática** (pose de referência, `q̇ = q̈ = 0`): `Jᵀ F = [0 0 m_p g 0 0 0]ᵀ`, com
`F_i = 7,43 N` em cada perna (39,2 N de peso, divididos por 6 pernas inclinadas 28°).

## 9. Controle (bloco `Controlador`; ganhos em `parametros_stewart.m`)

Usa-se torque calculado (linearização por realimentação) no espaço das pernas:

1. `e = L_ref − L`, `ė = L̇_ref − L̇`;
2. `a = L̈_ref + K_d ė + K_p e` (aceleração comandada das pernas);
3. pela restrição: `Jφ_X Ẍ = −J̇φ q̇ − Jφ_L a` (acelerações do disco compatíveis);
4. `F` = dinâmica inversa EL de `(q, q̇, [Ẍ ; a])`.

Com modelo perfeito, cada perna obedece a `ë + K_d ė + K_p e = 0`.

**Ganhos automáticos.** Dados o tempo de assentamento `t_s`, o critério (2 % ou 5 %) e o
amortecimento `ζ`, mede-se o tempo de assentamento do degrau de 2ª ordem para `ω_n = 1`. Como esse
tempo escala com `1/ω_n`, `ω_n = t_s(ω_n=1)/t_s`, `K_p = ω_n²` e `K_d = 2ζω_n`. Por exemplo,
`t_s = 0,25 s`, 2 % e `ζ = 1` dão `ω_n = 23,3 rad/s`, `K_p = 544,6` e `K_d = 46,7`. O assentamento
obtido na simulação foi de 0,248 s.

## 10. Trajetórias e referencial da ferramenta (`stewart_trajetoria.m`)

* As superfícies estão acima do disco (`z = f(x,y)`): **plano inclinado** de 12°, **elipsoide** (calota
  inferior, com a = 0,22, b = 0,18 e c = 0,12 m) e **superfície qualquer** (ondulada).
* Caminho no plano `xy` em forma de S: 20 cm em x e ±2,5 cm em y (`x = x0 + Lx·u`, `y = Ay·sin(2π(u − ½))`), percorrido em 4 s. A ferramenta acompanha a tangente do caminho, então o disco também gira em torno de z (ψ entre −38° e +38°).
* **Referencial da ferramenta** (v2 p. 3), formado por 3 vetores ortogonais:
  `z_f = n = (−f_x, −f_y, 1)/‖·‖` (normal), `x_f = t` (tangente à trajetória, projetada no plano
  normal a `n`) e `y_f = z_f × x_f` (produto vetorial). Assim `R = [x_f  y_f  z_f]` e a ferramenta
  não ataca a superfície de lado.
* A pose do disco é `p = p_TCP − R e`. A lei temporal é um polinômio de 5ª ordem (Cap. 5), com
  velocidade e aceleração nulas no início e no fim.

## 11. Espaço de trabalho (`stewart_workspace`, em app_stewart_dinamica.m)

O espaço de trabalho é calculado **antes** de definir a trajetória (v2), para uma orientação fixa do disco.
Numa grade 3D de 41 × 41 × 41 posições do TCP calcula-se a **margem de curso**

`m = min_i min(L_i − L_min, L_max − L_i)`.

`m > 0` significa que todas as pernas estão dentro do curso, e `m = 0` que alguma chegou ao fim de curso.
Pontos perto de singularidade (`cond(J) > 200`) recebem `m < 0`.

* A **fronteira** é a isosuperfície `m = 0`. Como `m` é uma função contínua, a borda sai lisa e fechada.
* Um **corte** na altura da trajetória mostra, em cores, quantos milímetros faltam para o fim de curso. A
  barra de cores é a legenda das margens.
* A trajetória é sobreposta. O título mostra o volume (≈ 0,18 m³) e a menor margem de curso ao longo da
  trajetória (≈ 123 mm, no elipsoide).

## 12. Verificações numéricas (`codigo/testes/testar_stewart.m`)

| teste | erro obtido |
|---|---|
| direta(inversa(X)) = X | 1e−15 |
| J = ∂L/∂X (diferenças finitas) | 1e−10 |
| Jφ = ∂Φ/∂q e J̇φ q̇ | 1e−11 |
| H1 + H2 = Ṁq̇ − ∂Ec/∂q (Christoffel) | 1e−10 |
| dinâmica direta(inversa) = q̈ | 1e−14 |
| energia conservada (F = 0, μ = 0) | 2e−12 J |
| equilíbrio estático | 1e−14 N |

## 13. Resultados de referência (simulação MATLAB puro / Octave, `simular_sem_simulink, em stewart_executar.m`)

A cadeia é a mesma do Simulink, com RK4 de passo 2 ms. A plataforma parte 4 mm abaixo do início da
trajetória, para mostrar o assentamento do controlador.

| superfície | erro máx. das pernas (t > 1 s) | assentamento 2 % | máx. ‖Φ‖ | máx. \|F − F_calc\| (t > 1 s) |
|---|---|---|---|---|
| plano inclinado | 3,6e−9 m | 0,250 s (pedido 0,25 s) | 6,6e−11 | 1,5e−6 N |
| elipsoide | 3,5e−9 m | 0,250 s | 6,8e−11 | 1,3e−6 N |
| superfície qualquer | 5,0e−9 m | 0,250 s | 6,8e−11 | 1,7e−6 N |

**Análise dos termos** (pico sobre as 6 pernas e o tempo):

| termo | plano | elipsoide | superfície qualquer |
|---|---|---|---|
| gravitacional | 23,6 N | 25,8 N | 23,8 N |
| inercial | 5,6 N | 6,0 N | 5,9 N |
| atrito viscoso | 2,8 N | 2,7 N | 2,5 N |
| centrífugo | 0,10 N | 0,07 N | 0,08 N |
| Coriolis | 0,01 N | 0,02 N | 0,07 N |

Na trajetória (20 cm em 4 s, velocidade máxima do disco ≈ 0,12–0,16 m/s, giro de ±38° em ψ), o termo
**gravitacional domina**. O **inercial** vem em seguida, porque o disco acelera e gira. O **atrito** fica
abaixo de 3 N. O **centrífugo** e o de **Coriolis** ficam abaixo de 0,1 N: são desprezíveis, como esperado
em baixas velocidades, porque crescem com o produto das velocidades (q̇²). A força do controlador coincide com a força calculada
pela dinâmica inversa assim que o erro inicial de 4 mm é corrigido. As figuras de `docs/figuras_octave/` são
da trajetória anterior (menor) e servem só de referência visual; os gráficos do relatório devem sair do
MATLAB (botão "Gráficos do relatório" do app e scopes).

## 14. Implementação no Simulink

Todas as equações acima rodam **dentro** dos blocos MATLAB Function do modelo `stewart_EL.slx`:

| bloco | equações (seções) |
|---|---|
| Planejamento de Trajetória (entrada: Clock) | §10: superfície, referencial da ferramenta e polinômio de 5ª ordem |
| Cinemática Inversa | §2 |
| Controlador | §9, que usa §4, §5 e §8 |
| Dinâmica Euler-Lagrange | §7: sistema `[M Jφᵀ; Jφ 0]` |
| Integrador q̇ / Integrador q | `q̈ → q̇ → q` (diagrama do quadro) |
| Cinemática Direta (entrada: `L` medido) | §3: Newton-Raphson, chute inicial na pose home |
| Dinâmica Inversa (ref) (entrada: `X`, `Ẋ`, `Ẍ` desejados) | §8: força calculada, comparada com a do controlador |
| Registro e Análise | §8 (decomposição dos termos) e Φ |
| Plataforma 3D (Simscape) (entrada: `q`) | só visual: Simscape Multibody com movimento imposto pelo `q` dos integradores, mais a superfície da tarefa e a trajetória desejada (arquivos STL); aparece no Mechanics Explorer |

Do MATLAB vão apenas parâmetros constantes (`par`) e condições iniciais (`q0`, `qd0`). Cada conta tem uma
única implementação (`codigo/blocos/`). O teste `testes/testar_stewart.m` (parte final) executa o texto de cada
bloco sem a pasta `blocos/` no path e confere, nas três superfícies:
* que a cinemática direta reproduz a pose integrada (diferença < 3e−9, igual à deriva de Φ);
* que a força do controlador coincide com a força da dinâmica inversa depois do transitório (≈ 5e−5 N);
* que a soma dos termos é igual à força e que Φ ≈ 0.
