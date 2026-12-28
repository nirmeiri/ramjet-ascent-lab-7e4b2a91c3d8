# Ramjet Ascent Lab (v3.2) — Offline MATLAB R2023b+ Tool

כלי אינטראקטיבי מלא ל-**MATLAB R2023b ומעלה**, מנותק רשת לחלוטין (**0 Toolboxes**, **0 חיבור אינטרנט**), המממש במלואו את **Phase 2 Ramjet Ascent Guidance Specification (v3.2)** כולל מודל אווירודינמי (`Drag + Lift`) ומודל מנוע (`(h, M) -> T`) הניתנים לטעינה ולשדרוג חופשי.

---

## הפעלה מהירה (Offline / Air-Gapped)

1. העתק את התיקייה `matlab/` לעמדת ה-MATLAB (R2023b ומעלה).
2. ב-MATLAB Command Window עבור לתיקייה והרץ:
   ```matlab
   cd('path/to/matlab');
   app = launch_ramjet_lab();
   ```
3. להרצת הדגמה ללא ממשק גרפי (Batch / Script):
   ```matlab
   addpath(genpath(pwd));
   run_headless_demo
   ```

---

## מה כלול בממשק האינטראקטיבי (6 לשוניות + סרגל משוואות קבוע)

### סרגל משוואות פיזיקליות קבוע (תמיד גלוי בתחתית החלון)
בכל לשונית מוצגות באופן קבוע:
- **משוואות התנועה 3-DOF ואיזון העילוי (`α_trim`):** $\dot{h}, \dot{V}, \dot{\gamma}, L(h, M, \alpha)$
- **חוק ההנחיה v3.2 וחוג ה-ER הסגור:** $M_{\mathrm{ref}}, G_{\mathrm{sens}}, K_p, \Delta h_{\mathrm{lin}}, \mathrm{max\_thrust}, \phi(t)$
- **חלון היעד הפעיל ומצב המודלים:** $|h_d-h| \le \Delta h_{\mathrm{tol}},\; |M_d-M| \le \Delta M_{\mathrm{tol}},\; |\gamma| \le \Delta\gamma_{\mathrm{tol}}$, ערכי $\gamma_0, m, S_{\mathrm{ref}}$ ושמות המודלים הטעונים.
- לחיצה על **`Equations (LaTeX)`** בסרגל העליון פותחת גיליון משוואות LaTeX מלא מוכן לדו"ח.

### 6 הלשוניות והסרטוטים
1. **`1. 3-DOF Simulator`**
   - שליטה בולטת בזווית פתיחה **$\gamma_0$** (סליידר + ספינר `0°–55°`), תנאי פתיחה/יעד, מסה, דחף, גרר ו-`φ_min`.
   - שליטה מלאה ב**חלון היעד בסוף** (`±dh_tol`, `±dM_tol`, `±dγ_tol`) המתעדכנת בזמן אמת בכל הגרפים ובמונטה קרלו.
   - 6 פרסטים מוכנים, סרגל נגינה (`Play / Pause / Scrubber`), כרטיס מאזן ובדיקת מרווח כונס אופליין (`M_ref(h₀) > M_min`).
   - **5 סרטוטים חיים:** מישור פאזה `(h, M)`, מעקב מאך `M(t) vs M_ref(t)`, זוויות `γ / γ_cmd / γ_trim / α_trim`, דיאגרמת כוחות חיה (`T, D, L`, קונוס מאך ולהבת מנוע), וגרף דחף/גרר + `φ(t)` עם ציר משני וסרט מצב `max_thrust`.
2. **`2. Monte Carlo`** — 4 פרסטים, `N = 30..200`, **4 סרטוטים:** Spaghetti `(h, M)`, Terminal Bullseye Box, Pass/Fail Envelope (`ΔT% vs M₀`), והיסטוגרמת Overshoot + גבול `a·τ²`, כולל טעינת כל ריצה ישירות ללשונית 1.
3. **`3. C1 Flare`** — **3 סרטוטים:** מיקרוסקופ תפר `C¹` (`v3.2` מול `v2.1`) עם סמן `dh`, מרוץ פלר (`h - h_d` מול זמן), וקפיצת מאך ביישור (`ΔM` מול `γ_entry` וקו `dM_tol`).
4. **`4. Bode & A4`** — חישוב בודה אנליטי ב-MATLAB נקי (ללא Control System Toolbox!) — **3 סרטוטים:** Bode Magnitude, Bode Phase + שולי פאזה, ויחס הגבר טרופוספירה `G_true/G_used` מול מאך עם `M_sing`.
5. **`5. Aero & Engine Models`** — טעינת מודל אווירודינמי ומודל מנוע (`.m` / `.mat` / `.csv`), עורך `ctx.extras`, בודק נקודה חיה, ו-**3 מפות מעטפת:** `(T_full - D)/m` עם קו `T=D` והמסלול הפעיל, מפת דחף `T_full(h, M)`, וגרף `L/D vs α` או מפת גרר `D(h, M)`.
6. **`6. Audit & v3.2 Code`** — מעבדת השוואה מול באגים ישנים (`v3.1` `er_backstop` דביק, קפיצת `dh_lin`, פלר `v2.1`, איפוס `s_climb`), טבלת Checklist חיה, וקוד `ramjet_hm_guidance.m` עם טלמטריה חיה.

---

## טעינת מודלים משלך + פתח לשדרוג הכניסות

הכלי מזהה אוטומטית את החתימה של כל קובץ `.m`, `.mat` או `.csv` שתטען בלשונית 5 (או דרך `app.setAeroModel(...)` / `app.setEngineModel(...)`).

### 1. מודל מנוע — התחלה פשוטה `(h, M) -> T` ושדרוג חלק
| רמה | חתימת פונקציה ב-`.m` | התנהגות בכלי |
|---|---|---|
| **רמה 1 (התחלה)** | `function T = my_engine(h, M)` | מקבל גובה `[m]` ומאך, מחזיר דחף מלא `[N]`. הכלי מחיל אוטומטית ויסות ER חלק כש-`max_thrust == false`. |
| **רמה 2 (ER מפורש)** | `function [T, mdot_f] = my_engine(h, M, phi)` | שליטה מלאה בתלות ב-`phi` ובספיקת הדלק `mdot_f [kg/s]`. |
| **רמה 3 (מבנה מורחב `ctx`)** | `function out = my_engine(ctx)` | מקבל struct מלא עם `h, M, phi, alpha, gamma, V, a_snd, rho, p_atm, T_atm, q_bar, mass, S_ref, max_thrust, t` וכן **`ctx.extras`** לכל פרמטר עתידי שתרצה להוסיף! מחזיר `struct('T', ..., 'T_full', ..., 'mdot_f', ...)`. |

### 2. מודל אווירודינמי (`Drag + Lift`) — פשוט או מורחב
| רמה | חתימת פונקציה ב-`.m` | התנהגות בכלי |
|---|---|---|
| **רמה 1 (ללא α)** | `function [D, L] = my_aero(h, M)` | גרר ועילוי `[N]` כפונקציה של `(h, M)` בלבד. |
| **רמה 2 (עם α)** | `function [D, L] = my_aero(h, M, alpha)` | `alpha` ברדיאנים — הכלי פותר אוטומטית `L(h, M, α_trim) = m(g·cosγ + V·γ̇)` בכל צעד! |
| **רמה 3 (מבנה מורחב `ctx`)** | `function out = my_aero(ctx)` | מחזיר `struct('D', ..., 'L', ...)` או מקדמים `struct('CD', ..., 'CL', ...)` עם גישה ל-`q_bar, S_ref, phi, mass, ctx.extras` ועוד. |

### 3. טבלאות `.csv` ו-`.mat`
- **Aero CSV:** עמודות `h, M, D, L` (או `h, M, alpha_deg, D_N, L_N`, או מקדמים `CD, CL`). ראה `examples/example_aero_table.csv`.
- **Engine CSV:** עמודות `h, M, T` (אופציונלי `mdot_f`, ואופציונלי עמודת `phi` לטבלה תלת-ממדית). ראה `examples/example_engine_table.csv`.
- **`.mat`:** משתני רשת `h_grid, M_grid` (ואופציונלי `alpha_deg_grid` / `phi_grid`) + טבלאות `D_table, L_table` (או `CD_table, CL_table`) / `T_table` (אופציונלי `mdot_f_table`).

### 4. API תכנותי מתוך MATLAB Command Window
```matlab
app = launch_ramjet_lab();
app.setAeroModel('examples/example_aero_simple_hm_alpha.m');
app.setEngineModel('examples/example_engine_simple_hm.m');
app.setModelExtras(struct('inletEfficiency', 0.96, 'roughnessFactor', 1.03));
out = app.getResults();
```
