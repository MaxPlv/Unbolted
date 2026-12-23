#!/bin/zsh
# Puts the site online in two steps, so that nobody gets a new page whose files have not arrived yet:
# a missing file would be remembered by the visitor's browser for a year (the files are marked "never changes").
#   scripts/web_deploy.sh          (needs: npx wrangler login, once)
set -e
cd "$(dirname "$0")/../web/unbolted"
export WRANGLER_SEND_METRICS=false WRANGLER_HIDE_BANNER=true
SITE=https://unbolted.relaxgames.studio
python3 ../../scripts/web_site.py | tail -1
put() { npx --yes wrangler@4 deploy --assets stage 2>&1 | grep -E "Success|Version ID|ERROR|error" }
if [[ -d last ]]; then
  rm -rf stage; cp -R last stage; cp public/assets/* stage/assets/          # the page that is online now, plus the new files
  echo "step 1: files"; put; sleep 75                                       # Cloudflare takes about a minute to spread a version
  for f in public/assets/*(.); do
    for i in 1 2 3; do c=$(curl -s -o /dev/null -w '%{http_code}' ${=CURL_ARGS} "$SITE/assets/${f:t}"); [[ $c == 200 ]] || { echo "$f answers $c, the page is left as it was"; exit 1; }; done
  done
fi
rm -rf stage; cp -R public stage; [[ -d last ]] && cp -n last/assets/* stage/assets/ || true    # pages already open still find their files
echo "step 2: page"; put
rm -rf last stage.tmp; cp -R public last; rm -rf stage
