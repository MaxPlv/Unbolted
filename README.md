# Unbolted

3D-машины, которые разбираются по деталям: ролики для YouTube и интерактивная страница.

| Папка | Что внутри |
|---|---|
| `scripts/` | модели машин, анимация, рендер, звук, графика, Shorts, выгрузка для сайта |
| `scripts/<car>/` | всё про одну машину: `defender`, `fj40` (`fj40_v1`, `fj40_v2` — версии вышедших роликов), `porsche911` |
| `web/` | главная со списком машин и общая страница машины (`page/home.html`, `page/index.html`), 3D-данные каждой машины (`fj40/`, `defender/`, `porsche911/`), библиотеки (`vendor/`), сайт для Cloudflare (`unbolted/`) |

Здесь только код и сайт. Рендеры, файлы Blender, звук, музыка, переводы, сверка с каталогами и чужие
материалы хранятся отдельно, поэтому скрипты звука и субтитров без них целиком не запустятся.

## Сайт

```bash
/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -P scripts/build.py -- --car fj40 --out build/fj40_web.blend
/Applications/Blender.app/Contents/MacOS/Blender -b build/fj40_web.blend --factory-startup -P scripts/web_export.py -- --out web/fj40 --tris 700000 --fine 0.003
.venv/bin/python scripts/web_float.py web/fj40   # не висят ли детали в воздухе после какого-нибудь шага; до web_pack
.venv/bin/python scripts/web_pack.py web/fj40
renderq --draft /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python-exit-code 1 -P scripts/web_shade.py -- web/fj40   # затенение щелей, всегда после web_pack; считает видеокарта, поэтому через очередь renderq
# вторая машина, Defender: те же четыре шага, данные из модели build/defender_v3.blend
CAR=defender /Applications/Blender.app/Contents/MacOS/Blender -b build/defender_v3.blend --factory-startup --python-exit-code 1 -P scripts/web_export.py -- --out web/defender
.venv/bin/python scripts/web_float.py web/defender   # не висят ли детали в воздухе после какого-нибудь шага; до web_pack
.venv/bin/python scripts/web_pack.py web/defender
renderq --draft /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python-exit-code 1 -P scripts/web_shade.py -- web/defender
# Porsche 911 (кузов несущий: опора — BASE в scripts/porsche911/webpage_units.py, а не рама)
/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -P scripts/build.py -- --car porsche911 --out build/porsche911.blend   # модель, 8–18 минут
.venv/bin/python scripts/web_codes_porsche.py   # номера деталей из сверки с каталогом -> scripts/porsche911/webpage_codes.py
CAR=porsche911 /Applications/Blender.app/Contents/MacOS/Blender -b build/porsche911.blend --factory-startup --python-exit-code 1 -P scripts/web_export.py -- --out web/porsche911 --tris 900000 --small 50 --loose 7   # до 5 ГБ памяти; повторный запуск быстрее: упрощённые сетки хранятся в build/
.venv/bin/python scripts/web_float.py web/porsche911
.venv/bin/python scripts/web_pack.py web/porsche911
renderq --draft /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python-exit-code 1 -P scripts/web_shade.py -- web/porsche911
# картинки для главной: целая машина и без кузова; после смены модели, на свежей сборке сайта
python3 scripts/web_site.py && node scripts/web_cards.mjs fj40 && node scripts/web_cards.mjs defender && node scripts/web_cards.mjs porsche911
scripts/web_deploy.sh        # собирает web/unbolted/public и выкладывает: сначала файлы, через минуту страницу
```
