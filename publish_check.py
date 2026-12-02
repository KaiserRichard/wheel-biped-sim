"""Reject private or prohibited content in this publish tree (not a history scan)."""
from pathlib import Path, PurePosixPath, PureWindowsPath
import gzip
import hashlib
import ipaddress
import json
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET
import zlib

ROOT = Path(__file__).resolve().parent
MAX_TEXT_BYTES = 10 * 1024 * 1024
MAX_HARDWARE_KICAD_BYTES = 24 * 1024 * 1024
# Exact simulated encoder replay input required by the frozen-encoder C test.
# This exception neither raises the general text limit nor accepts other binaries.
FIRMWARE_CORPUS = "firmware/tests/fz_data/healthy_corpus.bin"
FIRMWARE_CORPUS_SIZE = 29288458
FIRMWARE_CORPUS_SHA256 = "589b52d6d068c37199e4e75c9e6ae889e1f9b28f3b215eaa2d2db347987be9d4"
# Every pinned S11C replay corpus: exact path -> (bytes, SHA-256, runs, samples).
# The second entry is the simulated 30 N lateral-push replay used by the
# test_fz_lateral_push_replay C test. Each entry is checked in full; no other
# binary is accepted and the general text limit is unchanged.
FIRMWARE_CORPORA = {
    FIRMWARE_CORPUS: (FIRMWARE_CORPUS_SIZE, FIRMWARE_CORPUS_SHA256, 110, 976169),
    "firmware/tests/fz_data/lateral_lowmu_push_corpus.bin": (
        840576, "69972fb9dd1924359b0dddd038b344260543b8901bf3b34c38fab79a6eea15f9", 16, 28000),
}
PERCEPTION_IMAGE_LIMITS = {".png": 1024**2, ".jpg": 1024**2, ".jpeg": 1024**2, ".gif": 4 * 1024**2}
# Exact bytes of the reviewed perception visuals. See perception/README.md.
PERCEPTION_IMAGE_ALLOWLIST = {
    "perception/media/euroc-mh01.png": "21459bbb440e8e05f57492eae3cbb53c5ecdec6247a872c5d5b36f1eadff6b22",
    "perception/media/ground-plane-recall.png": "49250b7a65554e56506aeddf31d4ef8e21b08adc4117d853223f78321db72424",
    "perception/media/lab-obstacle-height.png": "9f6aeafec6776255fe1f977cc682e426d70130774ac78703dc0438087bbffafa",
    "perception/media/local-height-map.png": "ed56098a7dc9dd9519eb6775a3e88ca2765b28ff81d37aea8d4ce2af9723f30e",
    "perception/media/obstacle-camera.jpg": "78a22a9d833811a3deb21648111a37610167159b661e4712542a6468e4f661f5",
    "perception/media/obstacle-points.png": "e00cf8205a72d80ea1d5c37c5f71349a1ec2c58cf089953f78954c055e1a31de",
    "perception/media/scene-twin-approach.gif": "40c559407049fa905408c9ed681e85a16f13d846d6b24a5b0ea4dcba4d86eec9",
    "perception/media/yolo-depth-overlay.png": "93c47bafcba85aca20d660e4e7fb653849f3ad6eea58de40e59d5d4605234c0e",
}
HARDWARE_KICAD_HEADERS = {
    ".kicad_pcb": "(kicad_pcb",
    ".kicad_sch": "(kicad_sch",
    ".kicad_sym": "(kicad_symbol_lib",
}
PDF_ALLOWED_METADATA = {
    "title": {"", "WBR power board schematic", "WBR control board schematic"},
    "author": {""},
    "creator": {"", "Eeschema-PDF"},
    "producer": {"", "KiCad PDF"},
    "subject": {""},
    "keywords": {""},
}
# Split sample signatures so policy code and tests are scanned too, without exemptions.
blocked_words = ("con" + "ductor", "work" + "er", "tick" + "et")
blocked_names = ("thesis" + "_text.txt", "Thuyet_minh_Binh" + ".pdf")
blocked_path = "hazard" + "-frames"
# Central inventory: model families observed in inputs plus common spelling variants.
IMU_MODEL_PATTERNS = (
    r"(?<![A-Za-z0-9])BMI[ _-]?(?:088|085|160|270|323)(?![A-Za-z0-9])",
    r"(?<![A-Za-z0-9])MPU[ _-]?(?:6000|6050|6500|9250)(?![A-Za-z0-9])",
    r"(?<![A-Za-z0-9])ICM[ _-]?(?:20602|20608|20948|42605|42688)(?:[ _-]?P)?(?![A-Za-z0-9])",
    r"(?<![A-Za-z0-9])BNO[ _-]?(?:055|080|085|086)(?![A-Za-z0-9])",
    r"(?<![A-Za-z0-9])LSM" r"6(?:DS3|DSL|DSO|DSOX|DSV)(?![A-Za-z0-9])",
    r"(?<![A-Za-z0-9])ADIS[ _-]?16\d{3}(?![A-Za-z0-9])",
)
IMU_MODELS = re.compile("|".join(IMU_MODEL_PATTERNS), re.I)
blocked_patterns = [
    re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}"),
    re.compile(r"(?i)(?:api[_-]?key|access[_-]?token|secret)\s*[:=]\s*['\"]?[A-Za-z0-9/_+=.-]{12,}"),
    re.compile(r"(?i)(?:/" + "home" + r"/|/" + "Users" + r"/)[^/\s]+"),
    re.compile(r"(?i)[A-Z]:(?!//)[\\/]+[^\s\"<>]+"),
    re.compile(r"(?i)/" + r"mnt/[a-z]/[^\s\"'<>]+"),
    re.compile(r"\b(?:gh[pousr]_" + r"[A-Za-z0-9]{20,}|github_pat_" + r"[A-Za-z0-9_]{20,})\b"),
    re.compile(r"\bsk-" + r"(?:proj-|svcacct-|ant-(?:api\d+-)?)?[A-Za-z0-9_-]{20,}\b"),
    re.compile(r"(?i)\b(?:student[ _-]?(?:id|number)|matriculation|mssv|mã\s+số\s+sinh\s+viên)\s*[:=#-]?\s*\d{8,10}\b"),
    re.compile(r"(?i)\b\d{8,10}\s*\(?\s*(?:student[ _-]?id|mssv)\b"),
    re.compile(r"(?i)\b(?:co" + r"dex|cl" + r"aude)[_-]+[a-z0-9]+\b|\ba" + r"gy\b"),
    re.compile(r"(?i)\b(?:licen[cs]e|serial)[ _-]?(?:number|no\.?|key)\s*[:=#-]\s*[A-Z0-9][A-Z0-9-]{5,}\b"),
    re.compile(r"\bT\d{1,2}\b"),
]
FORBIDDEN_SUFFIXES = {
    ".npz", ".jpg", ".jpeg", ".webp", ".lic", ".step", ".stp", ".stl", ".obj", ".dae", ".slx",
    ".wrl", ".pdf", ".docx", ".bag", ".db3", ".pt", ".onnx", ".pem", ".pyc",
}
# Owner's own CAD meshes (29 Nov 2026): only these exact files may use a forbidden mesh suffix.
STL_ALLOWLIST = {
    'models/wbr_cad/meshes/chassis.stl': 'ad906d850dcdf802958d359aedb04d2d785fc96f61ec11e09662fd45ff02c4ba',
    'models/wbr_cad/meshes/left_front_lower.stl': '9b25080419bdb6797b730b913de5493cde4107ba150b5b1b66bff5a4349f4de4',
    'models/wbr_cad/meshes/left_front_upper.stl': '4f79460acca41b38f517f1b58bcabbc78f4f4b3c81c24446722d884e38c6b7e7',
    'models/wbr_cad/meshes/left_rear_lower.stl': '369050c545d77c40dbcd901cf88ad4663cabb8b8627fca89c89a64e60227901f',
    'models/wbr_cad/meshes/left_rear_upper.stl': '94bcb6da8e9ce04e9141019df49d334b9a603618e26c831e9de970c954524a96',
    'models/wbr_cad/meshes/left_wheel.stl': '83c916dbdef10baaac444f737f0d3c65c24d89e5142e11cd63aa17c8b1cbbd34',
    'models/wbr_cad/meshes/right_front_lower.stl': '0c829cf7b52add3945573a5ceb36eed37148c6d848651c396a34392892567a93',
    'models/wbr_cad/meshes/right_front_upper.stl': 'bf2dea64a8610d32c71aad64a04495e52f007d4f2ce3bae58d0cf22f62c702a5',
    'models/wbr_cad/meshes/right_rear_lower.stl': '3b4665dc05a6e137b756c9f8b0a3c9ef00fc4f58821a0390f08563c4c7d1f197',
    'models/wbr_cad/meshes/right_rear_upper.stl': '6660be9a6b3ee7ce68c21896f46e6263275bbe6e3fc448e2a9bdca8fb43e9ebc',
    'models/wbr_cad/meshes/right_wheel.stl': 'cb2cd2096c6c6202809ec09be391879e740e7f45dc41f05e58c291a1a73cbbf7',
}
FORBIDDEN_DIRS = {".venv", "venv", ".env", ".aws", ".agents", ".co" + "dex", ".cl" + "aude", "__pycache__", ".pytest_cache"}
# Only these reviewed PNG paths and exact bytes are accepted.
PNG_ALLOWLIST = {
    'studies/telecom_links/tel_lab/media/video_preview.png': '26598ef194679264f53d4018fe6e79633c677d63348daec25f29e175d1a87ee3',
    'studies/telecom_links/tel_lab/media/radio_estop.png': '1f2a5dc03f3c08d63f69150d18e3cc6cfdcf0dc89998133a7a138c848ebd8d1d',
    'studies/telecom_links/tel_lab/media/can_load.png': '5632b2be4d9eeafa906a6d710959f57b102ca5ad0f52543e87a8180d16ac6e2e',
    'studies/telecom_links/tel_lab/media/balance_boundary.png': 'd9adf3add538a177453ff0a7548af843b6dc7108df1761ce0f2542821c464e6c',
    'studies/telecom_links/tel_lab/media/aoi_balance.png': '12e1706a1f26a4117a10cbd1fe65cc3965b9870bea77411a01b1b6a454a7c902',
    'media/hardware/CTRL-rev3/pcb-3d.png': 'd428c34cd175b329ba134aec7fb204d14fe73da9efdc0f681508784e33b25f96',
    'media/hardware/CTRL-rev3/pcb-bottom.png': 'c6804906c57ab246bf794638447c4f3abb2e4c1b74c3f995f020dd3120b9cf58',
    'media/hardware/CTRL-rev3/pcb-top.png': '8d825f6051e05354a34f88b077469487ccc21e80ea2c9a31178b4184426b6859',
    'media/hardware/control-board-rev3/pcb-3d.png': 'c334c983e2bd8bd8e642ba8407461d5a358690a66fd1d111a3f8afbef295eae0',
    'media/hardware/control-board-rev3/pcb-bottom.png': 'f0447b26056bc3987d729492b28818a99a65c3a7fa2b5de835ede245f222d6ab',
    'media/hardware/control-board-rev3/pcb-top.png': '8496698e338fd12f6f3fa7e937f6a465016fdad757693c8b2665ebbd068b8d44',
    'media/hardware/motor-power-board-rev3/pcb-3d.png': '285a330008defc0380f277bd5a6e0aacc30f56983a5e7065c8c913ccd077d433',
    'media/hardware/motor-power-board-rev3/pcb-bottom.png': 'c3aa8db3557903e5ea177636a0fce001ae83847361b541a3a6d9d957cdaf8d65',
    'media/hardware/motor-power-board-rev3/pcb-top.png': '6c120267ea0a32320ef79053761745f72b15d970b8480b79b38289a6c3281808',
    'media/hardware/AUX-rev3/pcb-3d.png': '4b5ed95a89a133915febff41c82d63a430f6d7de1efcabe140346b41e13385b7',
    'media/hardware/AUX-rev3/pcb-bottom.png': '20fb0514cda8f8332115d4b048e5f9018024a0d943a481fa53993967015c49f4',
    'media/hardware/AUX-rev3/pcb-top.png': '789ea6cb5212f6a317d2a89efb01acf825b18546587c836b6a646680ab44c40e',
    'media/hardware/power-board-rev3/pcb-3d.png': '99c55c7006b7240b244a787318a57fc064d98cf49527fdc209fb582a1d589f64',
    'media/hardware/power-board-rev3/pcb-bottom.png': '001f69a7dbfcaf3300271f1939f662b51b4f684006ba2590a6014c047b910050',
    'media/hardware/power-board-rev3/pcb-top.png': '268f30470ec8c2493ec225ea84f5d391bf197f1b06132396d0a2cb955473f714',
    'media/figures/simulink/M12/M12_controller.png': '359559d188275ea8e50d6fffbf3517b0c4999814acfd7e61003053788bbbde54',
    'media/figures/simulink/M12/M12_mechanics.png': '9f003f9187eafca6e93855dfa35b171ef8d9b8a2e1757d88c612a9ef531282ae',
    'media/figures/simulink/M12/M12_overview.png': '3873452e1fcaa2135e3fd309185d2bb5579b187fd4637ff1bbd7491ca146bdbb',
    'media/figures/simulink/M12/M12_switched_drive.png': '713ecb8ba95ba5c7b57c6ed7e6de4bce596a43994dbcb9753caf1035a0d4269c',
    'media/figures/simulink/M13/M13_controller.png': 'f04464b87f5ed9a9e6483ffaa5eca58308729e473c34e08eadfadabed490a088',
    'media/figures/simulink/M13/M13_estimator.png': '01d5408d742a0bd9788a8a9a6e3bb37e9ba7022955d8e87787d60c6682d9d64d',
    'media/figures/simulink/M13/M13_mechanics.png': 'fc5a2e55a3c259c1a3c09cbbc9088bb3b369d50437257ffbca775d4e62bcc1df',
    'media/figures/simulink/M13/M13_overview.png': 'e8fc6311cb10b8ab82d592c620394e6eecd60e399166bc77e76c1d9bf4655b53',
    'media/figures/simulink/M14/M14_controller.png': '037446b95f113db404a4d3d06f1e5f9eac539696e074d57c63199b42842b1985',
    'media/figures/simulink/M14/M14_estimator.png': 'f7edb5385de6ff417fd8c09d99f7794c538036ab2aff6916d0ed825fe8d26e41',
    'media/figures/simulink/M14/M14_mechanics.png': '8eed85a477966843e65cd81afda61c60d8cffb383bbecb58ef738256e45f2798',
    'media/figures/simulink/M14/M14_overview.png': '820c01ac52f283a8dde177ee59edcd2cbf23c0fe6c2b800c4a6a58d4495e918b',
    'media/figures/simulink/M15/M15_controller.png': 'c0b531b4cf720a6571f2851aaac4ffcfa6652fbef571406bb40a92ed0466434c',
    'media/figures/simulink/M15/M15_estimator.png': '29de31bd0df98e7d660a25443fa5370e1ecb0ec9d79a3240e123dfe153f6df6d',
    'media/figures/simulink/M15/M15_mechanics.png': 'cba507a2116ea03fe6ed5b5fc5d6f71cf6d45df01cb19964baccee874ad43491',
    'media/figures/simulink/M15/M15_overview.png': '967d7680a088816f6bd894f26eaf3fbcd92e6d1f5dd78d9f9fdd8e24b97c39c6',
    'media/figures/simulink/M16/M16_controller.png': 'e64a3cc01df4cde9501660fb33b8ecc55ca2f625ba503f67dd1427f123be6fa3',
    'media/figures/simulink/M16/M16_estimator.png': '1e41b92eb2e98effe736379a024c1c945e590d950b07b6c3af03f9f9ac20e0b0',
    'media/figures/simulink/M16/M16_mechanics.png': 'f1aff7a381237704ad883e08fa7df12205ac9ad28017aa18b3db2f9a49b17894',
    'media/figures/simulink/M16/M16_overview.png': '8abae88d425ce60e0c364c3cf311bbdf6d3a705b249cb75e330b0e4bd7558f51',
    'studies/physical_ai/comms_impair/demo/hero_3d.png': '35ee3a82b78c37af7221322450ca55acd241babfab7099365e1a6a88b30aa756',
    'studies/physical_ai/dr_ablation/demo/hero_3d.png': 'e36bf1366a70895f5b994e0777c8940575c234fbb54022242d9ab47ca4363b7e',
    'models/wbr_cad/wbr_cad_hero.png': 'b4fe4654cfbc873171abed740a0168b29a1a6dee62598d16c409a59834fe331b',
    'studies/physical_ai/comms_impair/demo/age_cdf.png': '9dac3c4e52d9ad43fa6143114178f344098fa787dd0cfe86bd88a203e2c7d810',
    'studies/physical_ai/comms_impair/demo/metrics_by_condition.png': 'e06df60232bbcf7cdf8db5c6df62ea79e8a0e35af74a38befb88af5b1cd28a86',
    'studies/physical_ai/dr_ablation/robustness_vs_stage.png': '7a95d1793d9b1f06f1724cf9713f1547be0e59b0f3f875ed776cb0cd6b74bb72',
    'hardware/motor-power-board/motor_power_3d.png': '78ca05c1a80f05e9429b6497bca2bc988a6cb45aff40ecc27c79ec1ca2a4aa5b',
    'hardware/motor-power-board/motor_power_top.png': '703d5a0b8c8466b09cb09c9dd2a5899db1ef6d752c989a0bc2d96f2cf9113bc4',
    'hardware/motor-power-board/precharge_sensitivity.png': 'e5026ea33c4c051e06d53eb8990ed080f5dcb5978b5b3ca8be720bd5e0844b8a',
    'media/figures/gains.png': 'e6b34ddc3e9ba2e1b4b6874e0585fbeedba911e84eb9a5d72ed62c37a79f8838',
    'media/figures/hip_boundary.png': 'cc5e50c3498a0178e7b09aec53bb983d433552909bee83a8157d43685b620054',
    'media/figures/margins.png': '04f1bf66efb606056efd0bffa4311c93a75572b3d564dc59ba2785ac33593b3d',
    'media/figures/poles.png': 'd145498949cbe4f10d180c89d089b32ba8bdacc63f00a9958fcf9bcfa58d76da',
    'media/figures/simscape.png': 'd7bc6c9025fd26e37c2f83c1be014c8ec2933821a2b8607478f3ecff9be8cc57',
    'media/figures/simulink-dmbots-model.png': '924d5dd1ae0d05f28ca5bf19521d1edd3bdf42caaddd2652753ea007f0de3b05',
    'media/figures/m14-gate-history.png': '6342b5a89470958e66cb164ccfe1c39baea1863011eaace4c665e5d390993870',
    'media/figures/m14-nominal-mission.png': '59c66a64954e926f128d1a1b708dc3e8ad647d98c6fe12ef92a8df32664defac',
    'media/figures/m14-pitch-all-fixtures.png': '7f0613d86da149014150c42880fbbdd4d7171c9ac5f5a583d64c111a6bfa4ba7',
    'media/figures/m14-startup-fix.png': '8feb0eb5d78c8dd7a72ae13f553ddc6976b835242862729aafa09c4dc29e175b',
    'media/hardware/power-board.png': '897a09959997d5b980775a0e2131905ae06afdd97524f9a3161a64ff0f43871d',
    'media/hardware/control-board.png': '0ef5a8d4c2ee4f3b7dc30d8476895a6dc1aca29125494d6c355392a41e56082b',
    'media/figures/evidence/g2-monte-carlo-input-bins.png': '3076e74629dfb38e0eeeb96892f80458468bbe7dc00536e242425d3fee1d9528',
    'media/figures/evidence/g2-monte-carlo-pass-rates.png': '80e038d0a878feabb98f3df69b8f078c0a6db5006ddd071bf1546233e035470e',
    'media/figures/evidence/g3-full-stack-binned-drivers.png': '88a67165d04b2927d3135f8179dc115ba970f0dc1373111a77d875668131b859',
    'media/figures/evidence/g3-full-stack-pass-and-brake.png': '2662ae475cb1d2010e0817d6cc4b88c07958389a9ca7e9eb668519eb033051e8',
    'media/figures/evidence/r5-contact-rerun-contact-correction.png': 'ce304f198cb153d975587297fd8b94c6ed2c645891f5be66b005c97d7d93c1a5',
    'media/figures/evidence/s10-gyro-bias-accel-bias.png': '42628d4afe16ae29a8a9561b9f1a439c7c7d00a219f3dbf7fc5652ddb930aa90',
    'media/figures/evidence/s10-gyro-bias-gyro-drift.png': 'ba6964c62ed4a0808c5dc582c57f9b0621c911e0807266b6707154cd70a96cab',
    'media/figures/evidence/s5-firmware-predictor-gain-window.png': '5962e0a4b55b2a00e66685b6247f54a3244b0d62c9cb288605ceabae2787310b',
    'media/figures/evidence/s5-firmware-predictor-speed-step.png': 'b9bb9244f02b62b1c1d43f5052481437f47e4762fb42f771c6ae0a4a043faf2a',
    'media/figures/evidence/s6-estimator-in-loop-bias-and-drift.png': '950dbd11861277470deb85a0f2d1d6ea0870e9fd8f1f817f7c511e85709dd6ef',
    'media/figures/evidence/s7-wheel-loss-comp-shared-missions.png': '5953fb107a28ba40155ac3953fa529a45839989d1fc500dbabadbb29e3d0b97d',
    'media/figures/evidence/s8-rest-and-rolling-rolling-model.png': 'cdf7163cf6e41e6397f707926608416ebf698539cd78d54ba708be7a92c8d5e6',
    'media/figures/evidence/s8-rest-and-rolling-stop-reanchor.png': '3c99ffa7c69ca2ca72012574dced675db47dce84bbccbc073b1b637467953dbf',
    'media/figures/evidence/s9-balance-point-brake-handoff.png': '02ae9bd8f635174f39819d0fa6b2581a28a1b2fee05e3e0acb451ae72bfa5ac8',
    'media/figures/evidence/s9-balance-point-paired-braking.png': '1da9a0ad266e1fd4d644463cd75e73c904423ade04dde41f3a3fa7374f949810',
    'media/hardware/control-board-bottom.png': '634a258d824e663bb127b4bad7c66bc1b1e807ee3a25cbe17c9e4d821e6e1709',
    'media/hardware/control-board-perspective.png': '49c24ecf652261269e3c9561e0c731d37e7947cb720fc26d498af6726d254452',
    'media/hardware/control-board-top.png': 'e203a9830f0d2134bccbee26ceec9b9b95b7a1667b3aeb8e0567a30bb754166e',
    'media/hardware/power-board-bottom.png': '615ee0259cbb8695e535508c463dd2b3724121e48e0b6a336b1e5556b3bad7ba',
    'media/hardware/power-board-perspective.png': '44b8e9cde071194ad4e84abf1ee1ccf3ded6565fe3664729db29661fde4be757',
    'media/hardware/power-board-top.png': 'b4f74ad1d98e8085cd3b627cd789f7df3aae6801df73b2c6b3c352ac65d6d372',
    'media/figures/evidence/s11-packet-tolerance-fault-timing.png': '5666795aaa15623be6fcbaea7c5c9d64b863f57e67f6f06a78961c13905c0239',
    'media/figures/evidence/s11-packet-tolerance-gyro-drift.png': '07cfb0da58d08028ad2f68fd17ffc5d82b68c620fc4482ed349257a90acd6e93',
    'media/figures/evidence/s11-packet-tolerance-linear-margin.png': 'c7c1d27783f19b7d0b0dbd3b3facb9f7bdcd443c8fca2542a0b6899c9b4b9554',
    'media/figures/evidence/s11-packet-tolerance-paired-missions.png': '0e14392b391cbf115eddcd1a02dd62e6719f5b6a10ac4a9eb8b7ebad876346f0',
    'media/figures/evidence/s12-comms-in-loop-can-closed-loop.png': 'ae796375ab21d785f963313d7da66f1ee46558e32a07c51fa92b203dbfbf3c8b',
    'media/figures/evidence/s12-comms-in-loop-can-timing.png': '8f20b33f5678546151deed6e772eb8d4c2732c249e075bcc82a0066d34462042',
    'media/figures/evidence/s12-comms-in-loop-radio-stop.png': '65c21b011e7b8ceb71a03285e43deb987a7f7604c0f40267000671feb388988c',
    'media/figures/evidence/s12-comms-in-loop-watchdogs.png': '31f9997a52f45409abe0af7c32c125bf126783ddcb5820df1b9305ac25d880f0',
    'media/figures/evidence/s13-power-safety-motor-power.png': '159084a638336fb397f50b9ebcf93500337c2933d05609ca5b62ff0c5faf4c5d',
    'media/figures/evidence/s13-power-safety-regen-isolation.png': 'df3b24dca76da2713899c56eeb2ab0349d99afa55c72ace342e1903fdc0cd6af',
    'media/figures/evidence/s13-power-safety-sag.png': '39592175b524ec8cd20d0d039f37e5c49cb648a5a7f1eff9e8b7043c77096ea0',
    'media/figures/evidence/s14-sensitivity-radio-radio-policies.png': 'e29a40e5b1126065a30e84f5f4620d7c61e702e1a8463f609d0ec74586c16e16',
    'media/figures/evidence/s14-sensitivity-radio-radio-trace.png': '3495a1df85a79bb9671644fa7d689de3a952488a85430e98a70eecf4a50d699a',
    'media/figures/evidence/s14-sensitivity-radio-sensitivity-tornado.png': '0a556e6b818dd38d3aafcb01a762b0bbae2a40901b5bd733dd3e001bad857573',
    'docs/studies/figures/log-overlay.png': '4bde18346fe6b80c0eb482b1087720c8b1a78142e79d3d863fc6efedd50670cb',
    'docs/studies/figures/push3-comparison.png': '60f2dbfd255a11576c380168c2ec42c5c7f155d4162ac4b7c583fcb5a6c55564',
    'docs/studies/figures/push3b-pareto.png': 'b5db8990f07e802bf5cc8c9829d81878845c24649daa21fde4a1ec4fee7721b4',
    'docs/studies/figures/contact-sensitivity.png': '28e3fb7d63e1d9eda67b780ff02a9196bc458af127f16d785e6293778dda7c2c',
    'docs/studies/figures/monte-carlo-published-firmware.png': 'f98bec9e8dada1910ece2d29a64ca39dd9c8aa006f74186fac216f4224791ab8',
    'docs/studies/figures/figure-8-cross-track-error.png': 'f4b345520eec62742f1b87387bf45ba56be649243cd4e20f5a7ae6050ed8e5e3',
    'docs/studies/figures/figure-8-pose-comparison.png': 'adbaaba262c176ae25ec074ee036948e554b5ba094dd68dc0db273c4169ca226',
    'docs/studies/figures/lateral-push-root-cause.png': '36c847b004e99bf8be25c77e995c6340f468bd323c089c0890229cef97a492b5',
    'demo/overlay.png': '4bde18346fe6b80c0eb482b1087720c8b1a78142e79d3d863fc6efedd50670cb',
    'media/hardware/motor-power-board-perspective.png': '78ca05c1a80f05e9429b6497bca2bc988a6cb45aff40ecc27c79ec1ca2a4aa5b',
    'media/hardware/motor-power-board-top.png': '703d5a0b8c8466b09cb09c9dd2a5899db1ef6d752c989a0bc2d96f2cf9113bc4',
    'media/hardware/AUX-rev4/pcb-bottom.png': '19b8853ae6051f2c43af0a8b164cc37ca41b4fe650c6ab712ab5af2045fe566b',
    'media/hardware/AUX-rev4/pcb-top.png': '323b1c61fc5383ae19515779e212a58ba8e6df2b60e791743f6df469975ba0fd',
    'media/hardware/CTRL-rev4/pcb-bottom.png': '022830f83903dd266ab93ea9fca79933cbd4c1292cd9223b00df7cfa1599a9d3',
    'media/hardware/CTRL-rev4/pcb-top.png': '16d72b351cbcdf81da36d1b104bdc111a875bfe7bc5d11ad68fd17f8527945c8',
    'media/hardware/motor-power-board-rev4/pcb-bottom.png': '2ff8d3b58c1b16684d26276d2729bb4f0e49a3cc8f84631249f59dd42816bdfa',
    'media/hardware/motor-power-board-rev4/pcb-top.png': '304b015c807978e639ce1cfbf05fb9f003290ca316eee676cc8baf86cefec2c7',
}
# No compressed additions are approved in this P3-only batch.
GZIP_ALLOWLIST = frozenset()


def is_relative_path(value):
    return (isinstance(value, str) and bool(value) and "\\" not in value
            and not PureWindowsPath(value).drive and not PurePosixPath(value).is_absolute()
            and ".." not in PurePosixPath(value).parts and "://" not in value)


def receipt_paths_valid(value, key=""):
    if isinstance(value, dict):
        return all(receipt_paths_valid(v, k) for k, v in value.items())
    if isinstance(value, list):
        return all(receipt_paths_valid(v, key) for v in value)
    if isinstance(value, str) and (key in {"path", "file", "input", "output", "log", "executable"}
                                  or key.endswith(("_path", "_file"))):
        return is_relative_path(value)
    return True


def json_context(value):
    """Expose JSON scalar key/value context to the same text rules."""
    if isinstance(value, dict):
        return "\n".join((f"{key}: {item}" if not isinstance(item, (dict, list))
                           else json_context(item)) for key, item in value.items())
    if isinstance(value, list):
        return "\n".join(json_context(item) for item in value)
    return str(value)


def has_ip_address(text):
    for match in re.finditer(r"\b(?:\d{1,3}\.){3}\d{1,3}\b", text):
        try:
            ipaddress.IPv4Address(match.group())
        except ValueError:
            continue
        # Explicit version labels are not network endpoints.
        prefix = text[max(0, match.start() - 40):match.start()]
        if re.search(r"(?i)(?:version|python|matlab|numpy|scipy|release|firmware)\s*[:=v]?\s*$", prefix):
            continue
        return True
    return False


def png_metadata(raw):
    """Read PNG metadata, including compressed text, without inspecting pixel data."""
    if not raw.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("invalid PNG")
    chunks = []
    offset = 8
    while offset + 12 <= len(raw):
        size = int.from_bytes(raw[offset:offset + 4], "big")
        kind = raw[offset + 4:offset + 8]
        if offset + size + 12 > len(raw):
            raise ValueError("truncated PNG")
        data = raw[offset + 8:offset + 8 + size]
        if kind == b"zTXt":
            keyword, rest = data.split(b"\0", 1)
            data = keyword + b" " + zlib.decompressobj().decompress(rest[1:], MAX_TEXT_BYTES + 1)
        elif kind == b"iTXt":
            keyword, rest = data.split(b"\0", 1)
            compressed = rest[0]
            language, translated, payload = rest[2:].split(b"\0", 2)
            if compressed:
                payload = zlib.decompressobj().decompress(payload, MAX_TEXT_BYTES + 1)
            data = b" ".join((keyword, language, translated, payload))
        if kind not in {b"IDAT", b"IHDR", b"IEND", b"PLTE"}:
            if len(data) > MAX_TEXT_BYTES:
                raise ValueError("oversize PNG metadata")
            chunks.append(data)
        offset += size + 12
    return b"\n".join(chunks)


def mp4_metadata(raw):
    """Inspect container atoms, excluding compressed samples in mdat atoms."""
    chunks = []
    offset = 0
    while offset + 8 <= len(raw):
        size = int.from_bytes(raw[offset:offset + 4], "big")
        kind = raw[offset + 4:offset + 8]
        header = 8
        if size == 1:
            if offset + 16 > len(raw):
                return raw  # Malformed: conservatively inspect all bytes.
            size = int.from_bytes(raw[offset + 8:offset + 16], "big")
            header = 16
        elif size == 0:
            size = len(raw) - offset
        if size < header or offset + size > len(raw):
            return raw
        if kind != b"mdat":
            chunks.append(raw[offset:offset + size])
        offset += size
    return b"".join(chunks) + raw[offset:]


def jpeg_metadata(raw):
    """Return JPEG application and comment segments before the first scan."""
    if not raw.startswith(b"\xff\xd8") or not raw.endswith(b"\xff\xd9"):
        raise ValueError("invalid JPEG")
    offset = 2
    segments = []
    while offset + 4 <= len(raw) and raw[offset] == 0xff:
        marker = raw[offset + 1]
        if marker == 0xff:
            offset += 1
            continue
        size = int.from_bytes(raw[offset + 2:offset + 4], "big")
        if size < 2 or offset + 2 + size > len(raw):
            break
        if marker == 0xda:
            return b"\n".join(segments)
        if 0xe0 <= marker <= 0xef or marker == 0xfe:
            segments.append(raw[offset + 4:offset + 2 + size])
        offset += 2 + size
    raise ValueError("unreadable JPEG segments")


def hardware_pdf_text(raw):
    """Inspect PDF metadata and visible text with a PDF parser."""
    import pymupdf

    with pymupdf.open(stream=raw, filetype="pdf") as pdf:
        if not pdf.is_pdf or pdf.is_repaired or pdf.needs_pass or not pdf.page_count:
            raise ValueError("invalid or unreadable PDF")
        if pdf.get_xml_metadata() or pdf.embfile_count():
            raise ValueError("unexpected XMP metadata or embedded files")
        metadata = pdf.metadata
        if any((metadata.get(key) or "") not in allowed
               for key, allowed in PDF_ALLOWED_METADATA.items()):
            raise ValueError("unapproved PDF metadata")
        return "\n".join(page.get_text() for page in pdf)


def firmware_corpus_text(raw, rel=FIRMWARE_CORPUS):
    """Validate pinned binary records and expose their textual run names."""
    size, digest, expected_runs, expected_samples = FIRMWARE_CORPORA[rel]
    if len(raw) != size or hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError("changed corpus")
    magic, runs = struct.unpack_from("<4sI", raw)
    if magic != b"S11C" or runs != expected_runs:
        raise ValueError("bad corpus header")
    offset, samples, names = 8, 0, []
    for _ in range(runs):
        length = struct.unpack_from("<I", raw, offset)[0]
        offset += 4
        if not 0 < length < 128:
            raise ValueError("bad run name length")
        names.append(raw[offset:offset + length].decode("ascii"))
        offset += length
        count, has_imu = struct.unpack_from("<IB", raw, offset)
        if count == 0 or has_imu not in (0, 1):
            raise ValueError("bad run header")
        samples += count
        offset += 5 + count * 15 * 2
    if offset != len(raw) or samples != expected_samples:
        raise ValueError("bad corpus record count")
    return "\n".join(names)


def scan(root=None):
    root = Path(root) if root is not None else ROOT
    problems = []
    for directory, dirs, files in os.walk(root, followlinks=False):
        for name in list(dirs):
            path = Path(directory) / name
            rel = path.relative_to(root).as_posix()
            if path.is_symlink():
                problems.append(f"prohibited symlink: {rel}")
                dirs.remove(name)
            elif name == ".git":
                dirs.remove(name)
            elif name.lower() in FORBIDDEN_DIRS or name.lower().startswith('.venv'):
                problems.append(f"prohibited environment or generated directory: {rel}")
                dirs.remove(name)
        for name in files:
            path = Path(directory) / name
            rel = path.relative_to(root).as_posix()
            if path.is_symlink():
                problems.append(f"prohibited symlink: {rel}")
                continue
            suffix = path.suffix.lower()
            is_firmware_corpus = rel in FIRMWARE_CORPORA
            under_hardware = len(path.relative_to(root).parts) > 1 and rel.startswith("hardware/")
            is_hardware_pdf = under_hardware and suffix == ".pdf"
            kicad_header = HARDWARE_KICAD_HEADERS.get(suffix) if under_hardware else None
            perception_limit = PERCEPTION_IMAGE_LIMITS.get(suffix) if rel.startswith("perception/") else None
            perception_digest = PERCEPTION_IMAGE_ALLOWLIST.get(rel) if perception_limit else None
            if perception_limit and perception_digest is None:
                problems.append(f"unreviewed perception image: {rel}")
                continue
            if perception_limit and path.stat().st_size > perception_limit:
                problems.append(f"oversize perception image: {rel}")
                continue
            is_cad_mesh = suffix == ".stl" and STL_ALLOWLIST.get(rel) == hashlib.sha256(path.read_bytes()).hexdigest()
            if ((suffix in FORBIDDEN_SUFFIXES and not is_hardware_pdf and not perception_digest and not is_cad_mesh)
                    or name.lower().startswith(("trial_", ".env", "id_"))
                    or name.lower() == ".git" or blocked_path.lower() in rel.lower()):
                problems.append(f"prohibited file: {rel}")
            if any(n.lower() in rel.lower() for n in blocked_names) or IMU_MODELS.search(rel):
                problems.append(f"prohibited source or sensor filename: {rel}")
            if is_cad_mesh:
                continue  # hash-pinned binary mesh: text scans would read random float bytes
            is_figure = suffix == ".png" and (rel in PNG_ALLOWLIST or perception_digest is not None)
            is_video = suffix in {".mp4", ".gif"} or is_figure or perception_digest is not None
            if suffix == ".png" and not is_figure:
                problems.append(f"unreviewed PNG: {rel}")
                continue
            if suffix == ".gz" and rel not in GZIP_ALLOWLIST:
                problems.append(f"unapproved compressed data: {rel}")
                continue
            size_limit = MAX_HARDWARE_KICAD_BYTES if kicad_header else MAX_TEXT_BYTES
            if is_firmware_corpus:
                size_limit = FIRMWARE_CORPORA[rel][0]
            if not is_video and path.stat().st_size > size_limit:
                problems.append(f"oversize text or opaque data: {rel}")
                continue
            raw = path.read_bytes()
            if perception_digest and hashlib.sha256(raw).hexdigest() != perception_digest:
                problems.append(f"changed allow-listed perception image: {rel}")
                continue
            if is_figure and not perception_digest and hashlib.sha256(raw).hexdigest() != PNG_ALLOWLIST[rel]:
                problems.append(f"changed allow-listed PNG: {rel}")
            if suffix == ".gz":
                try:
                    with gzip.open(path, "rb") as stream:
                        raw = stream.read(MAX_TEXT_BYTES + 1)
                    if len(raw) > MAX_TEXT_BYTES:
                        problems.append(f"oversize decompressed data: {rel}")
                        continue
                except (OSError, EOFError):
                    problems.append(f"unreadable compressed data: {rel}")
                    continue
            if is_figure:
                try:
                    raw = png_metadata(raw)
                except (ValueError, IndexError, zlib.error):
                    problems.append(f"unreadable PNG metadata: {rel}")
                    continue
            if perception_digest and suffix in {".jpg", ".jpeg"}:
                try:
                    raw = jpeg_metadata(raw)
                except ValueError:
                    problems.append(f"unreadable JPEG metadata: {rel}")
                    continue
            if is_firmware_corpus:
                try:
                    text = firmware_corpus_text(raw, rel)
                except (ValueError, UnicodeDecodeError, struct.error):
                    problems.append(f"unreadable or changed firmware corpus: {rel}")
                    continue
            elif is_hardware_pdf:
                try:
                    text = hardware_pdf_text(raw)
                except ImportError:
                    problems.append(f"PDF inspection requires PyMuPDF: {rel}")
                    continue
                except (ValueError, RuntimeError):
                    problems.append(f"unreadable or unapproved PDF metadata: {rel}")
                    continue
            elif kicad_header:
                try:
                    text = raw.decode("utf-8-sig")
                except UnicodeDecodeError:
                    problems.append(f"unreadable KiCad text: {rel}")
                    continue
                if not re.match(re.escape(kicad_header) + r"\s", text.lstrip()) or "\0" in text:
                    problems.append(f"unreadable KiCad text: {rel}")
                    continue
            elif suffix == ".gif":
                text = "\n".join(v.decode("ascii", errors="ignore") for v in re.findall(rb"\x21\xfe[\x01-\xff]([\x20-\x7e]+)", raw))
            elif is_video:
                if suffix == ".mp4":
                    raw = mp4_metadata(raw)
                text = "\n".join(v.decode("ascii", errors="ignore") for v in re.findall(rb"[\x20-\x7e]{5,}", raw))
            else:
                text = raw.decode("utf-8", errors="ignore")
            if suffix == ".json":
                try:
                    text += "\n" + json_context(json.loads(raw))
                except (ValueError, UnicodeDecodeError):
                    pass  # Raw text still receives every content check.
            # Normalize serialized backslashes before inspecting JSON and text paths.
            text = text.replace("\\\\", "\\")
            if (rel == 'studies/ros2_hal/wbr_hal/package.xml' and
                    hashlib.sha256(raw).hexdigest() == 'd11215d4775dd2f44ad5be0139ebfc46b0bf940e5aab9e810bc8724db57faffc'):
                placeholder = ET.fromstring(raw).find('maintainer').attrib['email']
                text = text.replace(placeholder, '')
            if any(re.search(r"(?i)\b" + re.escape(t) + r"\b", text) for t in blocked_words):
                problems.append(f"prohibited internal term in {rel}")
            if any(t.lower() in text.lower() for t in blocked_names):
                problems.append(f"prohibited source document in {rel}")
            patterns = blocked_patterns[:-1] if is_video else blocked_patterns
            # The legacy internal-label rule must not reject the documented MIT
            # packet's bit-width field sequence. Other labels remain prohibited.
            workflow_text = re.sub(r"P16\s*\|\s*V12\s*\|\s*Kp12\s*\|\s*Kd12\s*" + r"\|\s*T" + r"12\b", "MIT frame fields", text)
            if has_ip_address(text) or IMU_MODELS.search(text) or any(
                    p.search(workflow_text if p is blocked_patterns[-1] else text) for p in patterns):
                problems.append(f"private or secret-like text in {rel}")
            if ("D435" + "i") in text and "136" in text:
                problems.append(f"prohibited camera-frame reference in {rel}")
            if suffix == ".json" and ("receipt" in name.lower() or name in {"SOURCE_MANIFEST.json", "verification.json"}):
                try:
                    if not receipt_paths_valid(json.loads(raw)):
                        problems.append(f"non-relative receipt path in {rel}")
                except (ValueError, UnicodeDecodeError):
                    problems.append(f"unreadable receipt in {rel}")
    return sorted(set(problems))


if __name__ == "__main__":
    findings = scan()
    if findings:
        print("\n".join(findings), file=sys.stderr)
        raise SystemExit(1)
    print("Publish scan passed.")
