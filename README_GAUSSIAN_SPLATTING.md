# JT_DJTELLO – Gaussian Splatting z Nerfstudiom

Ta dokument opisuje preverjeno namestitev in uporabo dela projekta, ki iz slik
drona DJI Tello izdela COLMAP-rekonstrukcijo ter jo uporabi za Gaussian
Splatting z metodo `splatfacto` v Nerfstudiu.

Dokument je pripravljen za laboratorijski računalnik z Windows 10/11 in grafično
kartico NVIDIA GeForce RTX 4080. Stanje konfiguracije: **2. september 2026**.

## 1. Trenutno preverjeno stanje

### Strojna in sistemska oprema

| Komponenta | Preverjena vrednost |
|---|---|
| GPU | NVIDIA GeForce RTX 4080, 16 GB |
| NVIDIA gonilnik | 591.86 |
| `nvidia-smi` CUDA | 13.1 – največja različica, ki jo podpira gonilnik |
| Sistemski CUDA Toolkit | 12.4 |
| CUDA Toolkit v okolju | 11.8 |
| Visual Studio | Visual Studio 2022 Community 17.8.3 |
| MSVC | 19.38 / toolset 14.38 |

Prikaz `CUDA Version: 13.1` v `nvidia-smi` ne pomeni, da mora biti PyTorch
preveden za CUDA 13.1. Za ta projekt se uporablja usklajena kombinacija
**PyTorch 2.1.2 + CUDA 11.8**, novejši NVIDIA gonilnik pa je z njo združljiv.

### Programske različice

| Paket/program | Različica |
|---|---|
| Conda okolje | `nerfstudio` |
| Python | 3.10.21 |
| NumPy | 1.26.4 |
| PyTorch | 2.1.2+cu118 |
| Torchvision | 0.16.2+cu118 |
| Nerfstudio | 1.1.5 |
| gsplat | 1.4.0 |
| nerfacc | 0.5.2 |
| tiny-cuda-nn | 2.0, commit `749dd70c...` |
| COLMAP | 4.1.1, CUDA build, commit `a0d785f` |
| CMake | 4.4.3 |
| Ninja | 1.13.2 |
| FFmpeg | nameščen iz `conda-forge` |

Preverjeno delujejo:

- zaznava RTX 4080 iz PyTorcha;
- uvoz `tinycudann`, `gsplat` in `nerfstudio`;
- ukazi `ns-process-data` in `ns-train`;
- COLMAP z vključeno podporo CUDA;
- FFmpeg;
- `pip check` brez pokvarjenih zahtev.

Opozorilo, da Windows ne podpira `torch.compile`, je pričakovano in ni napaka.
Pomeni le, da nekatere optimizacije na Windowsu niso na voljo.

## 2. Organizacija podatkov

Vsak Tello let se shrani v svojo mapo:

```text
C:\Users\lakfe\Desktop\JT_DJTELLO\
├── Slike\
│   ├── capture_20260826_172530\
│   ├── capture_drugi_let\
│   └── ...
├── nerfstudio_data\
│   ├── capture_20260826_172530\
│   └── ...
└── outputs\
```

Pri obdelavi kot vhod vedno uporabi mapo posameznega leta, ne celotne mape
`Slike`. Mešanje različnih letov lahko poslabša oceno položajev kamer ali v
rekonstrukcijo vključi neprimerne slike.

Primer uporabljenega zajema:

```text
C:\Users\lakfe\Desktop\JT_DJTELLO\Slike\capture_20260826_172530
```

## 3. Običajen zagon po odprtju računalnika

Odpri **Anaconda Prompt** in aktiviraj okolje:

```bat
conda activate nerfstudio
```

Preveri osnovne programe:

```bat
colmap version
ffmpeg -version
python -c "import torch; print(torch.__version__, torch.version.cuda, torch.cuda.get_device_name(0))"
```

Pričakovan glavni izpis je:

```text
COLMAP 4.1.1 ... with CUDA
2.1.2+cu118 11.8 NVIDIA GeForce RTX 4080
```

## 4. Trajna povezava COLMAP-a z okoljem

COLMAP je nameščen v:

```text
C:\Users\lakfe\Tools\colmap-x64-windows-cuda
```

V okolju obstaja ovojna datoteka:

```text
%CONDA_PREFIX%\Scripts\colmap.bat
```

Njena vsebina je:

```bat
@echo off
call "C:\Users\lakfe\Tools\colmap-x64-windows-cuda\COLMAP.bat" %*
```

Zato je COLMAP po `conda activate nerfstudio` trajno na voljo. Preverjanje:

```bat
where colmap
colmap version
```

## 5. Nujni popravek združljivosti: Nerfstudio 1.1.5 + COLMAP 4.1.1

Nerfstudio 1.1.5 uporablja starejši imeni parametrov:

```text
--SiftExtraction.use_gpu
--SiftMatching.use_gpu
```

COLMAP 4.1.1 pričakuje:

```text
--FeatureExtraction.use_gpu
--FeatureMatching.use_gpu
```

Brez popravka se `ns-process-data` ustavi z napako
`unrecognised option '--SiftExtraction.use_gpu'`.

### 5.1 Ustvari varnostno kopijo

V aktivnem okolju `nerfstudio` izvedi:

```bat
copy "%CONDA_PREFIX%\Lib\site-packages\nerfstudio\process_data\colmap_utils.py" "%CONDA_PREFIX%\Lib\site-packages\nerfstudio\process_data\colmap_utils.py.bak"
```

### 5.2 Zamenjaj obe imeni parametrov

```bat
python -c "from pathlib import Path; p=Path(r'%CONDA_PREFIX%\Lib\site-packages\nerfstudio\process_data\colmap_utils.py'); s=p.read_text(encoding='utf-8'); s=s.replace('--SiftExtraction.use_gpu','--FeatureExtraction.use_gpu').replace('--SiftMatching.use_gpu','--FeatureMatching.use_gpu'); p.write_text(s,encoding='utf-8'); print('Popravljeno:',p)"
```

### 5.3 Preveri popravek

```bat
findstr /n "use_gpu" "%CONDA_PREFIX%\Lib\site-packages\nerfstudio\process_data\colmap_utils.py"
```

V izpisu morata biti novi imeni `FeatureExtraction.use_gpu` in
`FeatureMatching.use_gpu`.

Ta popravek je treba ponoviti, če se Nerfstudio ponovno namesti ali nadgradi in
se datoteka `colmap_utils.py` prepiše. Obnovitev stare datoteke je mogoča z:

```bat
copy /Y "%CONDA_PREFIX%\Lib\site-packages\nerfstudio\process_data\colmap_utils.py.bak" "%CONDA_PREFIX%\Lib\site-packages\nerfstudio\process_data\colmap_utils.py"
```

## 6. Pretvorba Tello slik v Nerfstudio podatke

Za slike iz leta `capture_20260826_172530` uporabi:

```bat
ns-process-data images --data "C:\Users\lakfe\Desktop\JT_DJTELLO\Slike\capture_20260826_172530" --output-dir "C:\Users\lakfe\Desktop\JT_DJTELLO\nerfstudio_data\capture_20260826_172530" --matching-method exhaustive --camera-type perspective
```

Pomen pomembnih možnosti:

- `images`: vhod je mapa slik;
- `--matching-method exhaustive`: primerja vse pare slik; primerno za manjšo
  zbirko orbitalnega zajema (na primer približno 150 slik);
- `--camera-type perspective`: Tello kamero obravnava kot perspektivno kamero;
- ločena `--output-dir` ohrani izvorne slike nespremenjene.

Uspešen konec mora vse približno vsebovati:

```text
Done extracting COLMAP features.
Done matching COLMAP features.
Done COLMAP bundle adjustment.
COLMAP registered ... images
```

Za ta zajem je bil pred popravkom parametra postopek ustavljen takoj po
kopiranju slik; COLMAP-rekonstrukcija zato še ni bila ustvarjena. Po popravku
ponovno uporabi isti ukaz. Nerfstudio pred novim COLMAP zagonom odstrani staro
zbirko `database.db`, zato je ponovni zagon v isti izhodni mapi primeren.

Po uspešni obdelavi mora izhodna mapa vsebovati vsaj:

```text
nerfstudio_data\capture_20260826_172530\
├── images\
├── images_2\
├── images_4\
├── images_8\
├── colmap\
└── transforms.json
```

## 7. Prvi zagon Gaussian Splattinga

Pri prvem zagonu oziroma po posodobitvi CUDA razširitev je treba v istem
terminalu aktivirati MSVC:

```bat
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
```

Nato nastavi okolje za CUDA 11.8 in RTX 4080:

```bat
set "CUDA_HOME=%CONDA_PREFIX%"
set "CUDA_PATH=%CONDA_PREFIX%"
set "TORCH_CUDA_ARCH_LIST=8.9"
set "TCNN_CUDA_ARCHITECTURES=89"
set "MAX_JOBS=2"
set "NVCC_PREPEND_FLAGS=-DWIN32_LEAN_AND_MEAN"
```

Preveri prevajalnik in CUDA Toolkit:

```bat
where cl
where nvcc
nvcc --version
```

`where nvcc` mora najprej pokazati različico v okolju `nerfstudio`,
`nvcc --version` pa CUDA 11.8.

Pojdi v projektno mapo:

```bat
cd /d "C:\Users\lakfe\Desktop\JT_DJTELLO"
```

Zaženi Gaussian Splatting:

```bat
ns-train splatfacto --data "C:\Users\lakfe\Desktop\JT_DJTELLO\nerfstudio_data\capture_20260826_172530"
```

Prvi zagon lahko več minut prevaja CUDA razširitve. Terminala takrat ne zapiraj.
Med učenjem Nerfstudio izpiše Viewer URL, običajno:

```text
http://localhost:7007
```

Odpri ga v brskalniku na istem računalniku. Rezultati se pri zagonu iz projektne
mape privzeto shranjujejo pod:

```text
C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\
```

## 8. Ogled že naučenega modela

V mapi posameznega treninga poišči `config.yml`. Primer iskanja:

```bat
dir /s /b "C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\config.yml"
```

Če ukaz zaradi strukture podmap ne najde datoteke, uporabi:

```bat
dir /s /b "C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\*config.yml"
```

Viewer nato zaženi z dejansko najdeno potjo:

```bat
ns-viewer --load-config "C:\pot\do\treninga\config.yml"
```

## 9. Preverjanje namestitve

Celovit hitri preizkus:

```bat
python -m pip check
python -c "import torch, tinycudann, gsplat, nerfstudio; from importlib.metadata import version; print('Torch:',torch.__version__); print('Torch CUDA:',torch.version.cuda); print('GPU:',torch.cuda.get_device_name(0)); print('tinycudann:',version('tinycudann')); print('gsplat:',version('gsplat')); print('nerfstudio:',version('nerfstudio'))"
ns-process-data --help >nul && echo ns-process-data: OK
ns-train --help >nul && echo ns-train: OK
colmap version
```

Pričakovane različice:

```text
Torch: 2.1.2+cu118
Torch CUDA: 11.8
GPU: NVIDIA GeForce RTX 4080
tinycudann: 2.0
gsplat: 1.4.0
nerfstudio: 1.1.5
```

## 10. Ponovna izdelava okolja

Ta razdelek je namenjen ponovni namestitvi na drugem računalniku ali obnovi
okolja. Visual Studio 2022 z delovnim sklopom **Desktop development with C++**
in Git morata biti nameščena vnaprej.

```bat
conda create --name nerfstudio -y python=3.10
conda activate nerfstudio
python -m pip install --upgrade pip
python -m pip install "numpy==1.26.4" "setuptools==69.5.1" wheel
python -m pip install torch==2.1.2+cu118 torchvision==0.16.2+cu118 --extra-index-url https://download.pytorch.org/whl/cu118
conda install -c "nvidia/label/cuda-11.8.0" cuda-toolkit -y
python -m pip install cmake ninja
conda install -c conda-forge ffmpeg -y
```

Aktiviraj MSVC in nastavi spremenljivke iz 7. poglavja, nato namesti
`tiny-cuda-nn` brez Pipove izolacije:

```bat
python -m pip install --no-build-isolation "git+https://github.com/NVlabs/tiny-cuda-nn.git@749dd70c5afc5a9dadb85e5652ed65d55e0ba187#subdirectory=bindings/torch"
```

`--no-build-isolation` je nujen, ker `setup.py` tega commita uvaža
`pkg_resources` in `torch`; najnovejše izolirano gradilno okolje teh modulov ne
zagotovi pravilno.

Nato namesti preverjeno izdajo Nerfstudia:

```bat
python -m pip install "nerfstudio==1.1.5"
```

Na koncu ustvari COLMAP ovoj iz 4. poglavja in izvedi popravek združljivosti iz
5. poglavja.

## 11. Pogoste napake

### `Could not find ffmpeg`

```bat
conda install -c conda-forge ffmpeg -y
```

### `unrecognised option '--SiftExtraction.use_gpu'`

Izvedi popravek iz 5. poglavja. COLMAP 4.1.1 uporablja
`FeatureExtraction.use_gpu`.

### `ModuleNotFoundError: No module named 'pkg_resources'` pri tiny-cuda-nn

```bat
python -m pip install "setuptools==69.5.1" wheel
python -m pip install --no-build-isolation "git+https://github.com/NVlabs/tiny-cuda-nn.git@749dd70c5afc5a9dadb85e5652ed65d55e0ba187#subdirectory=bindings/torch"
```

### `where cl` ne najde ničesar

```bat
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
```

Aktivacija velja samo v trenutnem terminalu.

### Napačna CUDA arhitektura ali DLL napaka `_89_C`

RTX 4080 ima compute capability 8.9:

```bat
set "TORCH_CUDA_ARCH_LIST=8.9"
set "TCNN_CUDA_ARCHITECTURES=89"
```

Po potrebi ponovno prevedi `tiny-cuda-nn` z ukazom iz 10. poglavja.

### COLMAP registrira premalo slik

Preveri:

- ali so slike ostre in brez močne zameglitve zaradi gibanja;
- ali imajo zaporedni pogledi dovolj prekrivanja;
- ali je osvetlitev približno enaka;
- ali se objekt oziroma ozadje med zajemom ne premikata;
- ali je bil kot kamere med zaporednimi slikami dovolj majhen;
- ali je bil uporabljen samo en smiseln zajem oziroma let.

Za manjše Tello orbite uporabi `--matching-method exhaustive`.

## 12. Pravila za prihodnje zajeme

1. Vsak let shrani v svojo mapo `capture_<datum>_<čas>`.
2. Originalnih slik ne spreminjaj; filtrirane slike po potrebi shrani ločeno.
3. Odstrani močno zamegljene, temne in skoraj identične posnetke.
4. Ohrani veliko prekrivanja med zaporednimi pogledi.
5. Za vsak let uporabi svojo izhodno mapo z enakim imenom.
6. Pred treningom preveri število registriranih slik v zaključku COLMAP-a.
7. Ne nadgrajuj PyTorcha, Nerfstudia, gsplata ali CUDA Toolkita brez novega
   celovitega preizkusa.

---

**Kratek dnevni postopek:**

```bat
conda activate nerfstudio
ns-process-data images --data "C:\pot\do\capture_mape" --output-dir "C:\pot\do\nerfstudio_data\capture_mape" --matching-method exhaustive --camera-type perspective
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
set "CUDA_HOME=%CONDA_PREFIX%"
set "CUDA_PATH=%CONDA_PREFIX%"
set "TORCH_CUDA_ARCH_LIST=8.9"
set "MAX_JOBS=2"
cd /d "C:\Users\lakfe\Desktop\JT_DJTELLO"
ns-train splatfacto --data "C:\pot\do\nerfstudio_data\capture_mape"
```
