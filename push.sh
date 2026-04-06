#!/bin/bash
# SLAM 学习资源库 - 推送到 GitHub 脚本

cd /Users/peanut/Desktop/Clawfile

echo "🔧 设置 SSH remote..."
git remote set-url origin git@github.com:ldl2030/Slam_learning_ldl.git

echo "🔑 测试 SSH 连接..."
ssh -i ~/.ssh/id_ed25519_slam -o StrictHostKeyChecking=no -T git@github.com

if [ $? -eq 0 ]; then
    echo "✅ SSH 连接成功！"
    echo "🚀 开始推送..."
    GIT_SSH_COMMAND="ssh -i ~/.ssh/id_ed25519_slam -o StrictHostKeyChecking=no" git push -u origin main
    echo "✅ 推送完成！"
else
    echo "❌ SSH 连接失败"
    echo ""
    echo "请先将 SSH 公钥添加到 GitHub："
    echo "1. 复制公钥内容："
    cat ~/.ssh/id_ed25519_slam.pub
    echo ""
    echo "2. 访问：https://github.com/settings/keys"
    echo "3. 点击 'New SSH key'"
    echo "4. 粘贴公钥并保存"
    echo "5. 重新运行此脚本"
fi
