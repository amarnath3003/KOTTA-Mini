# Running KOTTA-mini Inside Autodesk Fusion 360

You have **two** ways to work with KOTTA-mini in Autodesk Fusion 360:

## Option A: Native Parametric Script (Editable Timeline + User Parameters + Joints)
1. Launch **Autodesk Fusion 360**.
2. Go to the **Utilities** tab -> click **Scripts and Add-Ins** (or press **`Shift + S`**).
3. Next to **My Scripts**, click the green **`+`** icon and select the folder:
   `c:\Projects\Design and CAD\KOTTA-mini\cad\fusion360_add_in\KOTTA_Mini_Generator`
4. Select `KOTTA_Mini_Generator` in the list and click **Run**.
5. Fusion 360 will build a brand-new Parametric Design containing:
   - Live **User Parameters** (`Modify -> Change Parameters`) bound to `cad/parameters.json`
   - Separate 3D-printable Components (`01_MainHub_CompactBox` through `07_Tibia_Foot`)
   - Toggleable `99_Reference_Hardware` component (MG996Rs, SG90s, ESP32, 12-Ch Controller, Buck, Battery Holder, Optional IMU, Stage 2 Raspberry Pi 3)
   - Live **Revolute Joints** on all 4 hips

## Option B: Direct Solid B-Rep Import (`.STEP`)
If you want to open the exact pre-built B-Rep solids immediately without running a script:
1. In Fusion 360, click **File -> Open -> Open from my computer**.
2. Navigate to `c:\Projects\Design and CAD\KOTTA-mini\cad\exports\step\` and open `KOTTA_Mini_Full_Assembly.step` (or any individual part `.step`).
