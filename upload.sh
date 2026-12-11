#!/usr/bin/env bash
# 一键上传到公司 Gitea(默认)
# 用法:  ./upload.sh "备注内容"            # 推到公司仓库(当前分支)
#        ./upload.sh --github "备注内容"   # 另外也推到 GitHub
#        ./upload.sh --main "备注内容"     # 顺便把公司 main 覆盖为当前分支头
# 公司仓库: http://103.164.32.14:30000/liuzhehao/weilong-robot.git (remote: allrank)
#          首次推送会提示输入账号/密码
set -euo pipefail
cd "$(dirname "$0")"

push_github=0; push_main=0; msg=""
for a in "$@"; do
    case "$a" in
        --github) push_github=1 ;;
        --main)   push_main=1 ;;
        *)        msg="$a" ;;
    esac
done
msg="${msg:-$(date +%m-%d) 更新}"

git add -A
if git diff --cached --quiet; then
    echo "✅ 没有新改动"
else
    git commit -m "$msg"
    echo "📦 本地提交完成: $msg"
fi

br=$(git rev-parse --abbrev-ref HEAD)
fail=0

echo "== 推送公司 Gitea ($br) =="
if timeout 120 git push allrank "$br"; then
    echo "✅ 公司 Gitea 上传成功"
    if [ "$push_main" = 1 ]; then
        if timeout 120 git push allrank "$br:main" --force; then
            echo "✅ 公司 main 已覆盖为 $br 的最新提交"
        else
            echo "❌ 覆盖 main 失败"; fail=1
        fi
    fi
else
    echo "❌ 公司 Gitea 推送失败(网络或账号问题), 本地提交已保留"; fail=1
fi

if [ "$push_github" = 1 ]; then
    echo "== 推送 GitHub ($br) =="
    for i in $(seq 1 5); do
        if GIT_TERMINAL_PROMPT=0 timeout 45 git push origin "$br" 2>/dev/null; then
            echo "✅ GitHub 上传成功"; break
        fi
        [ "$i" -eq 5 ] && { echo "⚠ GitHub 推送失败"; fail=1; }
        sleep 5
    done
fi

git status -sb | head -1
exit $fail
