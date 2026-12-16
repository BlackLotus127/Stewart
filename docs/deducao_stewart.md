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
L̈_i = u_iᵀ s̈_i + ṡ_iᵀ (I − u_i u_iᵀ) ṡ_i / L_i ,   s̈_i = p̈ + ω̇ × r_i + ω × (ω × r_i) ,   ω̇ = E η̈ + Ė η̇
```

## 3. Cinemática direta (bloco `Cinematica Direta`, `blocos/bloco_cinematica_direta.m`)

Na cadeia fechada não existe fórmula fechada. Usa-se a forma diferencial do Cap. 3 (Jacobiano inverso):

```
Ẋ_cd = J(X_cd)⁻¹ L̇ ,     X_cd(t) = X_0 + ∫ Ẋ_cd dt
```

com `L̇` medido nas pernas e `X_0` a pose inicial conhecida. No Simulink, o bloco calcula `Ẋ_cd` e um
integrador dá a pose. Nenhum método iterativo é usado.

## 4. Coordenadas generalizadas e restrições: **quais e quantas** (`blocos/bl_restricoes.m`)

Seguindo o método do quadro (cadeia fechada → coordenadas dependentes + multiplicadores):

```
q = [ x  y  z  φ  θ  ψ  L1  L2  L3  L4  L5  L6 ]ᵀ        (12 coordenadas)
```

**Cadeias fechadas:** contraindo cada perna a uma aresta, sobram 2 nós (base e disco) e 6 arestas, ou seja
`6 − 2 + 1 = 5` ciclos independentes (perna 1 + perna i, i = 2…6). Como a pose do disco é coordenada,
a perna 1 também ganha uma equação (ancora a pose) e as outras cinco fecham os cinco ciclos.

**São 6 equações de restrição**, uma por perna; cada uma compara o caminho pela perna (`B_i + L_i u_i`) com o
caminho pelo disco (`p + R P_i`) e elimina a direção `u_i` tomando a norma (forma do quadro e do PDF de referência):

```
Φ_i(q) = ‖s_i‖ − L_i = 0 ,    u_i = s_i/‖s_i‖ ,    i = 1, …, 6
```

Graus de liberdade: `12 − 6 = 6` (Grübler: 14 corpos, 18 juntas U/P/S → 6). Matriz das restrições (6 × 12):

```
Jφ(i,:) = [ u_iᵀ ,  (r_i × u_i)ᵀ E ,  −e_iᵀ ]   →   Jφ = [ J  −I₆ ]          Φ̇ = Jφ q̇ = 0
```

O bloco das pernas é `−I₆`, então as 6 restrições são **sempre independentes** (mesmo em singularidade
da plataforma, que é `posto J < 6`). A singularidade dos ângulos de Euler (`cos θ = 0`) é outra coisa
e não ocorre nas trajetórias.

Derivando mais uma vez, como no quadro: `Φ̈ = Jφ q̈ + J̇φ q̇ = 0  ⇒  Jφ q̈ = −J̇φ q̇`, com

```
(J̇φ q̇)_i = u_iᵀ [ (Ė η̇) × r_i + ω × (ω × r_i) ] + v_iᵀ (I − u_i u_iᵀ) v_i / ‖s_i‖ ,   v_i = ṗ + ω × r_i
```

## 5. Energias (`blocos/bl_modelo.m`)

Modelo de "figuras simples" (v2 p. 1):

* **disco superior** (com a ferramenta): cilindro maciço, `m_p = 4 kg`, `I_P = diag(m(3r²+h²)/12, idem, m r²/2)`;
* **cada perna = 2 corpos** (barras finas alinhadas com `u_i = s_i/‖s_i‖`), que **giram** com a junta U:
  cilindro (`m_c = 0,6 kg`, CM a `k_c = 0,175 m` da junta U) e haste (`m_a = 0,3 kg`, CM a `L_i − k_h` da junta U,
  `k_h = 0,175 m`), que também **desliza**. Inércias transversais `I_c`, `I_h`; giro em torno do próprio eixo desprezado.

```
u̇_i = A_i Ẋ ,   A_i = (I − u_i u_iᵀ) G_s,i / ‖s_i‖ ,   G_s,i = [ I₃  −[r_i]× E ]
v_cil = k_c u̇_i ,   v_haste = (L_i − k_h) u̇_i + L̇_i u_i ,   ω_perna = u_i × u̇_i

Por corpo, como no quadro: Ec_b = ½ m_b ṗ_CMᵀ ṗ_CM + ½ ω_bᵀ I_b ω_b ,  Ep_b = −m_b gᵀ p_CM ,
ṗ_CM = J_L q̇ ,  ω_b = J_A q̇  →  M = Σ_b ( m_b J_Lᵀ J_L + J_Aᵀ I_b J_A )
  disco:    J_L = [I₃ 0 0] ,               J_A = [0 E 0]
  cilindro: J_L = [k_c A_i  0] ,           J_A = [[u_i]× A_i  0]
  haste:    J_L = [(L_i−k_h) A_i  u_i e_iᵀ] , J_A = [[u_i]× A_i  0]

Ec = ½ m_p ṗᵀṗ + ½ ω_Pᵀ I_P ω_P + Σ [ ½ k_i ‖u̇_i‖² + ½ m_a L̇_i² ] = ½ q̇ᵀ M(q) q̇
k_i = m_c k_c² + I_c + m_a (L_i − k_h)² + I_h
M(q) = [ blkdiag(m_p I₃, E_bᵀ I_P E_b) + Σ k_i A_iᵀA_i      0
                          0                             m_a I₆ ]

Ep = − gᵀ ( m_p p + Σ [ m_c (B_i + k_c u_i) + m_a (B_i + (L_i − k_h) u_i) ] )
```

As derivadas `∂M/∂q` (para os coeficientes `D_ijk`) são analíticas: disco por `∂E_b/∂φ, ∂E_b/∂θ`; pernas por
`∂A_i/∂X_k` e `∂M/∂L_i = 2 m_a (L_i − k_h) A_iᵀA_i`. Assim H₁, H₂ e G têm contribuição das pernas.

## 6. Equação de Euler-Lagrange com multiplicadores

Conforme o quadro, com `L = Ec − Ep`:

```
Qext + τ = d/dt(∂Ec/∂q̇) − ∂Ec/∂q + ∂Ep/∂q + Jφᵀ λ        (Qext = Σ J_Lᵀ F + J_Aᵀ M externos)
```

Desenvolvendo (Cap. 4):

```
Qext + τ = M q̈ + H1(q̇²) + H2(q̇_j q̇_k) + G(q) + Jφᵀ λ
```

| termo | expressão | significado |
|---|---|---|
| `M q̈` | `M(q)` acima | inercial |
| `H1_i` | `Σ_j D_ijj q̇_j²` | centrífugo |
| `H2_i` | `Σ_{j<k} 2 D_ijk q̇_j q̇_k` | Coriolis |
| `G` | `[ [−m_p g; 0₃] − Σ w_i A_iᵀ g ;  −m_a gᵀu_i ]`, `w_i = m_c k_c + m_a (L_i − k_h)` | gravitacional (`∂Ep/∂q`) |
| `Jφᵀλ` | — | esforços de restrição (cadeia fechada) |
| `τ` | `[0₆ ; F]` | os atuadores agem só nas coordenadas `L_i` |

Coeficientes das orientações do professor (na literatura, símbolos de Christoffel):
`D_ijk = ½ (∂M_ij/∂q_k + ∂M_ik/∂q_j − ∂M_jk/∂q_i)` (com `D_ijk = D_ikj`, por isso o fator 2 em cada par `j<k`), com as derivadas de `M`:

```
∂M_rot/∂φ = (∂E_b/∂φ)ᵀ I_P E_b + E_bᵀ I_P (∂E_b/∂φ)      (idem para θ;  ∂/∂ψ = 0)
∂M_XX/∂X_k (pernas) = Σ k_i ( ∂A_iᵀ/∂X_k A_i + A_iᵀ ∂A_i/∂X_k )
∂M_XX/∂L_i = 2 m_a (L_i − k_h) A_iᵀ A_i
```

No código, a soma com `D_ijk` é feita pela forma equivalente (mesmo resultado, um laço só):
`H1 + H2 = Ṁ q̇ − ½ [ q̇ᵀ (∂M/∂q_i) q̇ ]_i`, `H1_i = Σ_j (∂M_ij/∂q_j − ½ ∂M_jj/∂q_i) q̇_j²`, `H2 = total − H1`.

## 7. Dinâmica direta: "fechar a cadeia" (bloco `Dinamica Euler-Lagrange`, `blocos/bloco_dinamica_EL.m`)

Juntando a equação de movimento e `Jφ q̈ = −J̇φ q̇`, obtém-se o sistema `A x = b` do quadro, de
dimensão 18 × 18 aqui:

```
[ M     Jφᵀ ] [ q̈ ]   [ τ − H1 − H2 − G + Qext ]
[ Jφ    0   ] [ λ  ] = [ −J̇φ q̇                  ]
```

Exatamente o quadro (`Jφ q̈ = −J̇φ q̇`), sem termo de correção. `Φ` é registrado durante a simulação:
partindo de `Φ = 0` e `Jφ q̇ = 0`, com passo de 1 ms, a violação máxima fica abaixo de 2e−10 m. Em seguida vêm os dois
integradores do diagrama: `q̈ → ∫ → q̇ → ∫ → q`, com as condições iniciais `q̇₀` e `q₀`.

## 8. Dinâmica inversa (bloco `Dinamica Inversa (ref)`, `blocos/bl_dinamica_inversa.m`)

Dado um movimento compatível `(q, q̇, q̈)`, há 12 equações e 12 incógnitas (`F` e `λ`):

```
[ S   −Jφᵀ ] [ F ; λ ] = M q̈ + H1 + H2 + G − Qext ,       S = [0₆ ; I₆]
```

Como o sistema é linear no lado direito, a força de cada perna se separa em
`F = F_inercial + F_centrífugo + F_Coriolis + F_gravitacional`. Essa decomposição
é usada na análise dos termos pedida no v2.

**Verificação estática** (pose de referência, `q̇ = q̈ = 0`), por trabalho virtual: `Jᵀ F = G_X + Jᵀ G_L`
(sem massa nas pernas seria `[0 0 m_p g 0 0 0]ᵀ`). Resultado: `F_i = 11,05 N` em cada perna.

## 9. Controle (bloco `Controlador`; ganhos em `parametros_stewart.m`)

Usa-se torque computado (PDF 7.2): PD no erro da **pose do disco** e dinâmica inversa EL no estado atual:

1. `e = X_ref − X`, `ė = Ẋ_ref − Ẋ` (ângulos contínuos; `X`, `Ẋ` = estados integrados);
2. `a_x = Ẍ_ref + K_d ė + K_p e` (aceleração comandada do disco);
3. pela restrição `Jφ q̈ + J̇φ q̇ = 0` com `Jφ = [J −I]`: `L̈_c = J a_x + J̇φ q̇`, `q̈_c = [a_x ; L̈_c]`;
4. `F` = dinâmica inversa EL de `(q, q̇, q̈_c)`: `[S −Jφᵀ][F; λ] = M q̈_c + H₁ + H₂ + G`
   (o mesmo que `Jᵀ F = Nᵀ b` com `N = [I; J]`, PDF 5.6).

Com modelo perfeito, `Ẍ = a_x` e cada componente da pose obedece a `ë + K_d ė + K_p e = 0`.

**Ganhos automáticos.** Com `ζ = 1`, `e(t)/e(0) = (1 + ω_n t) e^(−ω_n t)`; o assentamento no critério `ε`
(2 % ou 5 %) dá `(1 + z) e^(−z) = ε`, `ω_n = z/t_s` (PDF 7.1), com `z ≈ 5,834` (2 %) e `4,744` (5 %),
lido da resposta amostrada. Para `ζ ≠ 1`, mede-se o tempo de assentamento do degrau para `ω_n = 1` e usa-se
`ω_n = t_s(ω_n=1)/t_s`. Em ambos `K_p = ω_n²` e `K_d = 2ζω_n`. Por exemplo,
`t_s = 0,25 s`, 2 % e `ζ = 1` dão `ω_n = 23,3 rad/s`, `K_p = 544,6` e `K_d = 46,7`. O assentamento
obtido na simulação foi de 0,248 s.

## 10. Trajetórias e referencial da ferramenta (`stewart_trajetoria.m`)

* As superfícies estão acima do disco (`z = f(x,y)`): **plano inclinado** de 12°, **elipsoide** (calota
  inferior, com a = 0,22, b = 0,18 e c = 0,12 m) e **superfície qualquer** (ondulada).
* Caminho no plano `xy` em forma de S: 20 cm em x e ±2,5 cm em y (`x = x0 + Lx·u`, `y = Ay·sin(2π(u − ½))`), percorrido em 4 s. A ferramenta acompanha a tangente do caminho, então o disco também gira em torno de z (ψ entre −38° e +38°).
* **Leis de movimento** (Cap. 5, PDF 7.4, `bl_lei_temporal.m`), `ξ = (t − t_esp)/T`, `u̇ = s'/T`, `ü = s''/T²`:
  cúbica `3ξ² − 2ξ³`; **quíntica (padrão)** `10ξ³ − 15ξ⁴ + 6ξ⁵`; 7ª ordem `35ξ⁴ − 84ξ⁵ + 70ξ⁶ − 20ξ⁷`;
  parábola–reta–parábola com `ξ_b = 0,25`, `v = 1/(1 − ξ_b)`, `a = v/ξ_b`. Coeficientes pelas condições de contorno
  (sistema linear). A quíntica é a de menor grau com `s' = s'' = 0` nas pontas (sem salto de aceleração → sem degrau de força).
* **Referencial da ferramenta** (v2 p. 3), formado por 3 vetores ortogonais:
  `z_f = n = (−f_x, −f_y, 1)/‖·‖` (normal), `x_f = t` (tangente à trajetória, projetada no plano
  normal a `n`) e `y_f = z_f × x_f` (produto vetorial). Assim `R = [x_f  y_f  z_f]` e a ferramenta
  não ataca a superfície de lado.
* A pose do disco é `p = p_TCP − R e`. A lei temporal é um polinômio de 5ª ordem (Cap. 5), com
  velocidade e aceleração nulas no início e no fim.

## 11. Espaço de trabalho (`stewart_workspace`, em app_stewart_dinamica.m)

O espaço de trabalho é calculado **antes** de definir a trajetória (v2), para uma orientação fixa do disco.
Para orientação fixa, cada perna limita `p` a uma casca esférica (`L_min ≤ L_i ≤ L_max`); intersectam-se as
seis cascas e aplicam-se os limites de ângulo das juntas passivas e de interferência (PDF 7.4). Numa grade
3D de 41 × 41 × 41 posições do TCP calcula-se a **margem**

`m = min( min_i min(L_i − L_min, L_max − L_i), L_min(γU_max − max γU_i), L_min(γS_max − max γS_i), d_pernas − d_min )`

com `γU_i` = ângulo perna × normal da base (U, máx 60°), `γS_i` = ângulo perna × normal do disco (S, máx 75°)
e `d_pernas` = menor distância entre os eixos de duas pernas (mín 5 cm), em `blocos/bl_juntas.m`.
`m > 0` significa ponto válido, e `m = 0` que algum limite está ativo. Volume: 0,116 m³ (0,180 m³ só com os cursos).
Ao longo das trajetórias: U ≤ 50°, S ≤ 70°, distância ≥ 68 mm.
Pontos perto de singularidade (`cond(J) > 200`) recebem `m < 0`.

* A **fronteira** é a isosuperfície `m = 0`. Como `m` é uma função contínua, a borda sai lisa e fechada.
* Um **corte** na altura da trajetória mostra, em cores, quantos milímetros faltam para o limite mais próximo. A
  barra de cores é a legenda das margens.
* A trajetória é sobreposta. O título mostra o volume (≈ 0,116 m³) e a menor margem de curso ao longo da
  trajetória (≈ 123 mm, no elipsoide).

## 12. Verificações numéricas (`codigo/testes/testar_stewart.m`)

| teste | erro obtido |
|---|---|
| direta diferencial: J⁻¹ L̇ = Ẋ | 1e−16 |
| J = ∂L/∂X (diferenças finitas) | 1e−10 |
| Jφ = ∂Φ/∂q e J̇φ q̇ | 1e−11 |
| H1 + H2 = Ṁq̇ − ∂Ec/∂q (coeficientes D_ijk) | 1e−10 |
| dinâmica direta(inversa) = q̈ | 1e−14 |
| energia conservada (F = 0) | 2e−10 J |
| equilíbrio estático | 1e−14 N |

## 13. Resultados de referência (simulação MATLAB puro / Octave, `simular_sem_simulink, em stewart_executar.m`)

A cadeia é a mesma do Simulink, com RK4 de passo 1 ms. A plataforma parte 4 mm abaixo do início da
trajetória, para mostrar o assentamento do controlador.

| superfície | erro máx. das pernas (t > 1 s) | assentamento 2 % | máx. \|Φ\| | máx. \|F − F_calc\| (t > 1 s) |
|---|---|---|---|---|
| plano inclinado | 3,7e−9 m | 0,250 s (pedido 0,25 s) | 1,4e−10 m | 0,9e−6 N |
| elipsoide | 3,6e−9 m | 0,250 s | 1,5e−10 m | 0,9e−6 N |
| superfície qualquer | 5,1e−9 m | 0,250 s | 1,9e−10 m | 1,1e−6 N |

**Análise dos termos** (pico sobre as 6 pernas e o tempo; modelo com massa, giro e peso das pernas):

| termo | plano | elipsoide | superfície qualquer |
|---|---|---|---|
| gravitacional | 36,8 N | 40,5 N | 37,0 N |
| inercial | 6,8 N | 7,4 N | 7,3 N |
| centrífugo | 0,30 N | 0,23 N | 0,26 N |
| Coriolis | 0,10 N | 0,11 N | 0,09 N |

Na trajetória (20 cm em 4 s, velocidade máxima do disco ≈ 0,12–0,16 m/s, giro de ±38° em ψ), o termo
**gravitacional domina**. O **inercial** vem em seguida, porque o disco acelera e gira. O **centrífugo** e o de **Coriolis** ficam entre 0,1 e 0,3 N (agora com a parte das pernas): são pequenos, como esperado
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
| Cinemática Direta (entrada: `L̇` medido) | §3: Ẋ = J⁻¹ L̇ + integrador, a partir da pose inicial |
| Dinâmica Inversa (ref) (entrada: `X`, `Ẋ`, `Ẍ` desejados) | §8: força calculada, comparada com a do controlador |
| Registro e Análise | §8 (decomposição dos termos) e Φ |
| Plataforma 3D (Simscape) (entrada: `q`) | só visual: Simscape Multibody com movimento imposto pelo `q` dos integradores, mais a superfície da tarefa e a trajetória desejada (arquivos STL); aparece no Mechanics Explorer |

Do MATLAB vão apenas parâmetros constantes (`par`) e condições iniciais (`q0`, `qd0`). Cada conta tem uma
única implementação (`codigo/blocos/`). O teste `testes/testar_stewart.m` (parte final) executa o texto de cada
bloco sem a pasta `blocos/` no path e confere, nas três superfícies:
* que a cinemática direta reproduz a pose integrada (diferença < 3e−9, igual à deriva de Φ);
* que a força do controlador coincide com a força da dinâmica inversa depois do transitório (≈ 5e−5 N);
* que a soma dos termos é igual à força e que Φ ≈ 0.

## Complementos (circuitos, multiplicadores e robustez)

* **Os 5 circuitos.** `Ψ_j = B₁ + L₁u₁ + R(P_j − P₁) − B_j − L_j u_j = Φ_j u_j − Φ₁ u₁` (j = 2…6): circuito
  base → perna 1 → disco → perna j → base. Com o fechamento da perna 1 (que fixa `p`), equivale às 6 restrições
  `Φ_i = 0`. Um 6º circuito seria `Ψ₃ − Ψ₂` (redundante). Mantendo os ângulos α, β das juntas U seriam 21 coordenadas
  e 15 restrições; eliminando-os pela norma (como no quadro), 12 e 6. Os dois dão 6 GDL.
* **Multiplicadores.** Linha de `L_i`: `−λ_i = F_i − (m_a L̈_i + H_L,i + G_L,i)` = força axial que a perna transmite
  ao disco na junta esférica (não é a força do atuador).
* **Teste de robustez.** `par.carga` (campo "Carga desconhecida" no app): só a planta (`bloco_dinamica_EL`) usa o disco
  com `k = (m_p + carga)/m_p`. Com 0,4 kg no plano: erro permanente de 1,27 mm em z (sem ação integral).
