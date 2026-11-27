# Motor estimates from size: published datasheet points for small motors

Scout D1. Question: when a CAD component is marked as a motor and no datasheet is given, can the software estimate stall torque, no-load speed and rotor inertia from housing diameter D, length L (mm) and mass (g)?

Template note: no `knowledge/TEMPLATE-*.md` exists in the repo (the `knowledge/` folder did not exist before this run), so this file uses the section layout requested in the brief. Options are listed with evidence; no option is picked for the product.

Units: torque converted from the source unit (oz·in x 0.00706155 = N·m; kgf·cm x 0.0980665 = N·m; N·cm x 0.01 = N·m; mN·m x 0.001 = N·m). "n/f" = not found in the opened source. "n/p" = not published by that source.

## 1. Brushed DC can motors (no gearbox)

| # | Motor (source label) | D (mm) | L (mm) | Mass (g) | Stall torque (N·m) | No-load speed (rpm) | Rotor inertia (gcm²) | Source URL |
|---|---|---|---|---|---|---|---|---|
| B1 | Maxon RE 13, 1.2 W, row 1 V | 13 | n/f | 15 | 0.00286 | 11600 | 0.358 | https://www.maxongroup.com/medias/sys_master/root/8992309116958/EN-22-132.pdf |
| B2 | Maxon RE 13, 0.75 W, row 0.6 V | 13 | n/f | 15 | 0.00171 | 6900 | 0.358 | https://www.maxongroup.com/medias/sys_master/root/8992309379102/EN-22-136.pdf |
| B3 | Maxon RE 13, 1.5 W graphite, row 1.2 V | 13 | n/f | 15 (EN-22-140 same page family gives 17) | 0.00407 | 13300 | 0.358 | https://www.maxongroup.com/medias/sys_master/root/8992309575710/EN-22-139.pdf |
| B4 | Maxon RE 13, 2.5 W, row 2.4 V | 13 | n/f | 24 | 0.00995 | 10600 | 0.681 | https://www.maxongroup.com/medias/sys_master/root/8992309248030/EN-22-134.pdf |
| B5 | Maxon RE 13, 3 W graphite, row 3 V | 13 | n/f | 24 (EN-22-144 gives 27) | 0.00744 | 12000 | 0.681 | https://www.maxongroup.com/medias/sys_master/root/8992309837854/EN-22-143.pdf |
| B6 | Maxon RE 16, 2 W, row 1.8 V | 16 | n/f | 21 | 0.00583 | 7730 | 0.65 | https://www.maxongroup.com/medias/sys_master/root/8992313638942/EN-22-147.pdf |
| B7 | Maxon RE 16, 4.5 W, row 4.8 V | 16 | n/f | 40 | 0.0263 | 12700 | 1.73 | https://www.maxongroup.com/medias/sys_master/root/8992313835550/EN-22-150.pdf |
| B8 | Faulhaber 1016 K 012 SR (12 V variant) | 10 | 15.9 (unlabelled dimension on drawing, unverified) | 6.5 | 0.00232 | 14100 | 0.12 | https://www.im-tek.com/docs/faulhaber-1016k012sr-dc-micromotor-570297.pdf |
| B9 | Mabuchi RF-500TB, 12 V row | n/f (drawing shows Ø32.0, not labelled as body) | n/f | 45 | 0.0113 (5 V row: 0.00686, 3100 rpm) | 5500 | n/p | https://cdn.shopify.com/s/files/1/0633/8016/0738/files/MC-05-07_Spec_Sheet.pdf |
| B10 | Mabuchi RS-380PH-4045 (10.5 V row) | n/f | n/f | 80 (approx.) | 0.0941 (RS-380PH-3270 row: 0.0931 at 15,200 rpm) | 21900 | n/p | https://www.electro-tech-online.com/custompdfs/2011/01/rs_380ph.pdf |
| B11 | Pololu 130-size brushed, item 1117 (6 V) | 20 (from 25 x 15 x 20 mm box, axis not labelled) | 25 (box, unverified) | 18 | stall torque not listed (n/p; stall current 800 mA at 6 V) | 11500 | n/p | https://pololu.com/product/1117/specs |
| B12 | Pololu FA-130 (Tamiya 980112M), 3 V | n/f | n/f | n/f | 0.00353 (0.5 oz·in) | 12300 | n/p | https://pololu.com/product/77/specs |

Not found: no opened source gave a verified motor length L for any Maxon RE 13/16 point, and no datasheet for 280, 370 or 385 sizes with both dimensions and stall torque was opened in this run. Maxon mass values differ between pages for the same model (RE 13: 15, 17, 24, 27 g). The Maxon tables were extracted without column headers in some pages; row-to-value mapping was inferred and is marked as such in the source text.

## 2. Hobby servos (box-shaped, not cylindrical; D x L does not apply)

| # | Servo | Box size (mm) | Mass (g) | Stall torque at 4.8 V (N·m) | Speed at 4.8 V (s/60°) | Gear | Source URL |
|---|---|---|---|---|---|---|---|
| S1 | TowerPro SG90 | 23.1 x 12.2 x 29.0 | 9.0 | 0.1765 (1.80 kgf·cm) | 0.10 | plastic | https://bit.nkust.edu.tw/~csshieh/teach/111A/mc/datasheet/SG90.pdf |
| S2 | T-Pro SG90 | 22.0 x 11.5 x 27 | 9.0 | 0.1177 (1.2 kgf·cm) | 0.12 | n/f | https://bit.nkust.edu.tw/~csshieh/teach/111A/mc/datasheet/SG90.pdf |
| S3 | SG90-class servo (file named SG92R; page content labelled SG90) | 22.2 x 11.8 x 31 (approx.) | 9 | 0.1765 (1.8 kgf·cm) | 0.1 (voltage n/f) | n/f | https://cse.unl.edu/~jfalkinburg/cse_courses/2019/236/SG92R_servo_datasheet.pdf |
| S4 | Tower Pro 9g | 26 x 13 x 24 | 9 | 0.1177 (1.2 kgf·cm); 0.157 (1.6 kgf·cm at 6.0 V) | 0.12 (0.11 at 6 V) | all nylon | https://bit.nkust.edu.tw/~csshieh/teach/111A/mc/datasheet/SG90.pdf |
| S5 | TowerPro MG996R (metal gear) | 40.7 x 19.7 x 42.9 | 55 | 0.9218 (9.4 kgf·cm at 4.8 V); 1.0787 (11 kgf·cm at 6 V) | 0.17 at 4.8 V; 0.14 at 6 V | metal | https://courses.ece.cornell.edu/ece5990/ECE5725_Spring2020_Projects/May_15_Demo/Smart%20Lock/W_pp445_yl656/datasheet/MG996R_Tower-Pro.pdf |

Servo speed is given as time per 60° (not rpm), so no no-load rpm is computed for servos.

## 3. Small BLDC outrunners (drone motors)

| # | Motor | D x L or H (mm) | Mass (g) | KV | Stall torque | Other | Source URL |
|---|---|---|---|---|---|---|---|
| D1 | T-Motor MN2204 2300KV | Φ27 x 16.5 (page says "Dia*Len") | 23 | 2300 | n/p | 2–3S; 8 A continuous | https://buddyrc.com/products/t-motor-mn2204-2300kv-brushless-motor-on-sale |
| D2 | Lumenier RX2204-14 2300KV | 27 x 15 (axis not labelled) | 23.3 | 2300 | n/p | 2–4S; 15 A continuous (60 s) | https://www.getfpv.com/lumenier-rx2204-14-2300kv.html |
| D3 | T-Motor Velox V2306 V3.0 | Ø27.9 x 30.65 | 32.6 (2550KV) to 33.8 (1750KV), incl. cable | 1500 / 1750 / 1950 / 2550 | n/p | 4S–8S by KV | https://rcdrone.top/products/t-motor-velox-v2306-v3-brushless-racing-freestyle-drones-motor |
| D4 | T-Motor PACER V2 P2306 | Φ28.6 x 30 | 28.4 (excl. cable), 31.7 (incl.) | 1950 / 2550 | n/p | 1950KV for 6S, 2550KV for 4S | https://store.tmotor.com/goods-1115-P2306+V2.html |
| D5 | iFlight XING 2306 (Unibell) | φ29.5 x 18.7 (overall only) | 33.1 / 33.4 (incl. wire) | 1700 / 2450 | n/p | peak 37.2 A / 44.6 A | https://shop.iflight.com/xing-x2306-2-6s-fpv-nextgen-motor-unibell-pro709 |

Stall torque is not published for any of the five drone motors. The sources give overall motor dimensions only; no stator-only dimensions were found. Not found: an opened AS2204 KV1700 page returned no product data (nitroplanes.com), so it is not counted.

## 4. NEMA stepper motors (holding torque vs frame)

| # | Motor | Frame (mm, flange) | Body L (mm) | Mass (g) | Holding torque (N·m) | Source URL |
|---|---|---|---|---|---|---|
| N1 | Pololu 1204 (NEMA 8, SOYO) | 20 x 20 | 30 | 60 | 0.01766 (2.5 oz·in) | https://pololu.com/product/1204/specs |
| N2 | Pololu 2256 (NEMA 8) | 20 x 20 | 42 | 80 | 0.02966 (4.2 oz·in) | https://pololu.com/product/2256/specs |
| N3 | OMC 8HS12-0506S (NEMA 8) | 20 x 20 | 28 (page title says 30) | 80 (see caveat) | 0.012 (1.2 N·cm) | https://www.omc-stepperonline.com/nema-8-unipolar-1-8deg-1-8ncm-2-55oz-in-0-5a-5-75v-20x20x30mm-6-wires.html |
| N4 | Nanotec ST2018M0804-A (NEMA 8) | 20 | n/f | n/f | 0.03 (3 N·cm) | https://nanotec.com/eu/en/products/440-st2018m0804-a |
| N5 | OMC 11HS12-0674S (NEMA 11) | 28 x 28 | 33 | 110 | 0.070 (7 N·cm) | https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-6ncm-8-5oz-in-0-67a-3-8v-28x28x31mm-4-wires-it.html |
| N6 | OMC 11HS18-0674S (NEMA 11) | 28 x 28 | 45 | 180 | 0.100 (10 N·cm) | https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-9-5ncm-13-5oz-in-0-67a-4-6v-28x28x45mm-4-wires-en-gb.html |
| N7 | OMC 11HS20-0674S (NEMA 11) | 28 x 28 | 51 | 190 | 0.120 (12 N·cm) | https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-12ncm-17oz-in-0-67a-6-2v-28x28x51mm-4-wires.html |
| N8 | Pololu 1206 (NEMA 11, SOYO) | 28 x 28 | 45 | 140 | 0.0918 (13 oz·in; page also says 950 g·cm = 0.0932) | https://pololu.com/product/1206/specs |
| N9 | Pololu 1208 (NEMA 14, SOYO) | 35 x 35 | 28 | 140 | 0.0989 (14 oz·in) | https://pololu.com/product/1208/specs |
| N10 | Pololu item 2267 (NEMA 17 type, 42 x 38) | 42 x 42 | 38 | n/f | 0.363 (3.7 kgf·cm) | https://www.Pololu.com/product/2267/resources |
| N11 | Pololu item 1200 (NEMA 17 type, 42 x 48) | 42 x 42 | 48 | n/f | 0.314 (3.2 kgf·cm) | https://pololu.com/product/1200/resources |
| N12 | OMC 17HS19-2004D-B025 (NEMA 17) | 42 x 42 | 48 | 200 (page lists it under brake specification; may be brake only) | 0.59 | https://www.omc-stepperonline.com/nema-17-stepper-059nm84ozin-w-brake-friction-torque-025nm354ozin-17hs19-2004d-b025.html |
| N13 | Joy-it NEMA17-06 (42SHD4425-24BH) | 42 x 42 | 70 | n/f | 0.59 | https://www.joy-it.net/files/files/Produkte/NEMA17-06/NEMA17-06_Datasheet_2025-11-24.pdf |

Caveats: N3 gives 80 g for a 28 mm body, the same as the 42 mm-long N2; N3's title says 20x20x30 mm while its spec says 28 mm, so it is inconsistent and is flagged. Stepper rotor inertia, and mass for NEMA 17 points N10, N11, N13, was not found in the opened sources.

## 5. Scaling rules and scatter (computed in this run from the points above)

Fits use y = k·x through the origin; k is the geometric mean of y/x; scatter = min and max of (data / fit).

| Family | Rule | Constant k | n | data/fit min–max | max/min |
|---|---|---|---|---|---|
| Steppers, all frames (N1–N13) | T = k·D²·L (N·m, mm) | 2.88e-6 | 12 | 0.37–2.42 | 6.5 |
| Steppers NEMA 8 only (N1–N3) | T = k·D²·L | 1.41e-6 | 3 | 0.76–1.26 | 1.65 |
| Steppers NEMA 11 only (N5–N8) | T = k·D²·L | 2.78e-6 | 4 | 0.94–1.08 | 1.15 |
| Steppers NEMA 17 only (N10–N13) | T = k·D²·L | 5.09e-6 | 4 | 0.73–1.37 | 1.88 |
| Brushed can, all (B1–B10) | T = c·m (N·m per g) | 3.28e-4 | 10 | 0.35–3.58 | 10.3 |
| Brushed can, rotor inertia (5 verified points B1, B4, B6, B7, B8) | J = c·m·D² (gcm² per g·cm²) | 0.0155 | 5 | 0.78–1.19 | 1.53 |
| Servos (S1–S5) | T = c·m (N·m per g) | 0.0167 | 6 rows (2 distinct masses) | 0.78–1.18 | 1.50 |
| BLDC outrunners (D1–D5) | m = c·D²·L (g per mm³) | 1.68e-3 | 5 | 0.69–1.27 | 1.84 |

Reading the table: the D²·L rule is usable for NEMA 8/11/17 separately (about 1.2–1.9x scatter) but not across frames (6.5x), because NEMA 17 holding torque is a design choice between 0.31 and 0.59 N·m at similar frames. Brushed can torque does not fit mass (10x), because the RS-380 (80 g, 0.094 N·m) and RE 13 (15 g, 0.0017–0.0041 N·m) are different designs. Brushed can rotor inertia fits J ≈ 0.0155·m·D² within 1.5x, which is the best-supported estimate in this set. Servos and BLDC have no inertia data. Brushed can D·L torque fits could not be made because no source gave a verified length for the can points.

Torque from 1 kgf·cm servo values is at 4.8 V unless stated; stepper holding torque is at rated current, not at a voltage.

## 6. Which family a cylindrical "can" without gearbox most likely is

Best fit: brushed DC can motor (Maxon RE, Faulhaber, Mabuchi style). Evidence: it is the only family here where the housing is a cylinder, which is the shape the user describes; its datasheets give rotor inertia, stall torque, mass and no-load speed together (B1–B8); and it is the family with the lowest verified scatter for inertia (1.5x). Steppers are square-frame, servos are boxes, and BLDC outrunners are short, wide bells with no published stall torque. The gap: no verified length L exists for the can points, so a D²·L torque rule for brushed cans cannot be fitted from this run, and the mass-based torque rule scatters 10x.

## 7. Not verified / blocked

- Maxon RE 13/16 motor lengths L: not in any opened page text (drawing not extracted).
- Mass conflicts for the same Maxon model across pages (see section 1).
- 280, 370, 385 brushed sizes with verified dimensions and stall torque: not found in this run.
- NEMA 8 mass (80 g for 28 mm body, N3) is inconsistent with N1 (60 g, 30 mm) and is flagged.
- Stepper rotor inertia: not found. BLDC stall torque: not published by any opened source.
- Tamiya/FA-130 mass and dimensions: not in the opened page (pololu.com/product/77/specs).
- The Joy-it NEMA17-06 page is a datasheet PDF with mass not listed.
- Pololu 2267 and 1200 mass: not listed on the opened resource pages.
- AS2204 KV1700 (nitroplanes.com): page returned no product content.
- Velox V2306 page on getfpv.com failed (client error); the rcdrone.top copy was used.

## 8. Sources opened (URL and what was read)

Maxon (all PDF datasheets, read via WebFetch):
- https://www.maxongroup.com/medias/sys_master/root/8992309116958/EN-22-132.pdf: RE 13 1.2 W, mass, variant table (B1)
- https://www.maxongroup.com/medias/sys_master/root/8992309379102/EN-22-136.pdf: RE 13 0.75 W, variant table (B2)
- https://www.maxongroup.com/medias/sys_master/root/8992309575710/EN-22-139.pdf: RE 13 1.5 W graphite (B3)
- https://www.maxongroup.com/medias/sys_master/root/8992309641246/EN-22-140.pdf: RE 13 1.5 W graphite, mass 17 g (conflict noted)
- https://www.maxongroup.com/medias/sys_master/root/8992309248030/EN-22-134.pdf: RE 13 2.5 W (B4)
- https://www.maxongroup.com/medias/sys_master/root/8992309837854/EN-22-143.pdf: RE 13 3 W (B5)
- https://www.maxongroup.com/medias/sys_master/root/8992309903390/EN-22-144.pdf: RE 13, mass 27 g (conflict noted)
- https://www.maxongroup.com/medias/sys_master/root/8992310067230/EN-22-145.pdf: RE 13 3 W, mass 24 g
- https://www.maxongroup.com/medias/sys_master/root/8992309510174/EN-22-138.pdf: RE 13 2 W, variant table (mapping inferred)
- https://www.maxongroup.com/medias/sys_master/root/8992313638942/EN-22-147.pdf: RE 16 2 W (B6)
- https://www.maxongroup.com/medias/sys_master/root/8992313835550/EN-22-150.pdf: RE 16 4.5 W (B7)
- https://www.maxongroup.com/medias/sys_master/root/8992309116958/EN-22-132.pdf is listed above; the search index also returned EN-22-117 etc., not opened.

Brushed others:
- https://www.im-tek.com/docs/faulhaber-1016k012sr-dc-micromotor-570297.pdf: Faulhaber 1016 K 012 SR, spec table and drawing (B8)
- https://cdn.shopify.com/s/files/1/0633/8016/0738/files/MC-05-07_Spec_Sheet.pdf: Mabuchi RF-500TB spec sheet (B9)
- https://www.electro-tech-online.com/custompdfs/2011/01/rs_380ph.pdf: Mabuchi RS-380PH datasheet (B10)
- https://pololu.com/product/1117/specs: Pololu 130-size brushed motor (B11)
- https://pololu.com/product/77/specs: Pololu FA-130 (Tamiya) motor (B12)

Servos:
- https://bit.nkust.edu.tw/~csshieh/teach/111A/mc/datasheet/SG90.pdf: SG90 TowerPro, T-Pro, Tower Pro 9g rows (S1, S2, S4)
- https://cse.unl.edu/~jfalkinburg/cse_courses/2019/236/SG92R_servo_datasheet.pdf: SG92R-file servo (S3)
- https://courses.ece.cornell.edu/ece5990/ECE5725_Spring2020_Projects/May_15_Demo/Smart%20Lock/W_pp445_yl656/datasheet/MG996R_Tower-Pro.pdf: MG996R (S5)

BLDC:
- https://buddyrc.com/products/t-motor-mn2204-2300kv-brushless-motor-on-sale: T-Motor MN2204 (D1)
- https://www.getfpv.com/lumenier-rx2204-14-2300kv.html: Lumenier RX2204-14 (D2)
- https://rcdrone.top/products/t-motor-velox-v2306-v3-brushless-racing-freestyle-drones-motor: T-Motor Velox V2306 V3 (D3)
- https://store.tmotor.com/goods-1115-P2306+V2.html: T-Motor PACER V2 P2306 (D4)
- https://shop.iflight.com/xing-x2306-2-6s-fpv-nextgen-motor-unibell-pro709: iFlight XING 2306 (D5)
- https://nitroplanes.com/02p-motor-as2204-kv1700.html: opened, no product data (not used)

Steppers:
- https://pololu.com/product/1204/specs: NEMA 8, 20x30 (N1)
- https://pololu.com/product/2256/specs: NEMA 8, 20x42 (N2)
- https://www.omc-stepperonline.com/nema-8-unipolar-1-8deg-1-8ncm-2-55oz-in-0-5a-5-75v-20x20x30mm-6-wires.html: NEMA 8 8HS12-0506S (N3)
- https://nanotec.com/eu/en/products/440-st2018m0804-a: NEMA 8 ST2018M0804-A (N4)
- https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-6ncm-8-5oz-in-0-67a-3-8v-28x28x31mm-4-wires-it.html: NEMA 11 11HS12-0674S (N5)
- https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-9-5ncm-13-5oz-in-0-67a-4-6v-28x28x45mm-4-wires-en-gb.html: NEMA 11 11HS18-0674S (N6)
- https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-12ncm-17oz-in-0-67a-6-2v-28x28x51mm-4-wires.html: NEMA 11 11HS20-0674S (N7)
- https://pololu.com/product/1206/specs: NEMA 11, 28x45 (N8)
- https://pololu.com/product/1208/specs: NEMA 14, 35x28 (N9)
- https://www.Pololu.com/product/2267/resources: NEMA 17 type 42x38 (N10)
- https://pololu.com/product/1200/resources: NEMA 17 type 42x48 (N11)
- https://www.omc-stepperonline.com/nema-17-stepper-059nm84ozin-w-brake-friction-torque-025nm354ozin-17hs19-2004d-b025.html: NEMA 17 17HS19-2004D-B025 (N12)
- https://www.joy-it.net/files/files/Produkte/NEMA17-06/NEMA17-06_Datasheet_2025-11-24.pdf: NEMA17-06 datasheet, 42x42x70 (N13)

Opened but not used for data (wrong page or no content): https://www.joy-it.net/files/files/Produkte/NEMA17-07GM/NEMA17-07GM_Datasheet_2025-11-24.pdf (returned the Joy-it home page). https://www.getfpv.com/drone-brands/tmotor/t-motor-velox-v2306-v3-motor-1500kv-1750kv-1950kv-2550kv.html (client error, not fetched).
