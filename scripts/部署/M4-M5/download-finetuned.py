"""Download/check the dated M4 model using the existing no-clobber downloader.

Does not install packages, load third-party code, change defaults or start ROS.
"""
import argparse
import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]


def download(repo, check=False):
    repo = Path(repo).resolve(strict=True)
    manifest = json.loads((repo / 'scripts/部署/M4-M5/resources/finetuned-20261207.json').read_text(encoding='utf-8'))
    asset = manifest['onnx']
    destination = repo / 'lib/m4_onnx/model' / asset['name']
    if not (repo / 'lib/m4').is_dir() or not (repo / 'lib/m4_onnx').is_dir():
        raise ValueError('先复用已有lib/m4及lib/m4_onnx；本工具不安装或重建环境')
    source = (repo / 'scripts/冲突库下载/install_m4_onnx_deps.sh').read_text(encoding='utf-8')
    code = source.split('# BEGIN MODEL DOWNLOAD\n', 1)[1].split('# END MODEL DOWNLOAD', 1)[0]
    namespace = {'__name__': 'm4_reused_downloader'}
    exec(compile(code, 'install_m4_onnx_deps.sh:model-download', 'exec'), namespace)
    namespace['MODEL_SIZE'] = asset['bytes']
    namespace['MODEL_SHA256'] = asset['sha256']
    if check:
        if not namespace['verified'](destination):
            raise ValueError('日期模型不存在或SHA不符，请先下载；不会用原验收模型替代')
        status = 'verified'
    else:
        status = namespace['download_model'](destination, asset['url'])
    return {'status': status, 'path': str(destination), 'sha256': asset['sha256']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, default=REPO, help='Actual ai4 directory containing the existing dependency directories')
    parser.add_argument('--check', action='store_true', help='Check only; no download or installation')
    args = parser.parse_args()
    try:
        print(json.dumps(download(args.repo, args.check), ensure_ascii=False))
    except (OSError, ValueError, IndexError) as error:
        parser.exit(2, '新模型获取失败；未覆盖旧模型或环境：' + str(error) + '\n')


if __name__ == '__main__':
    main()
