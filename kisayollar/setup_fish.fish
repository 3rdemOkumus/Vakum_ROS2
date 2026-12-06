# Mevcut Fish terminalinde source ile çalıştır.
set -l script (status filename)
set -l root (realpath (dirname "$script")/..)
alias --save rnode (string escape -- "$root/kisayollar/node.sh")
alias --save rbuild (string escape -- "$root/kisayollar/build.sh")
alias --save rpub (string escape -- "$root/kisayollar/publisher.sh")
alias --save rsub (string escape -- "$root/kisayollar/subscriber.sh")
alias --save rstatus (string escape -- "$root/kisayollar/status.sh")
alias --save rpull (string escape -- "$root/kisayollar/pull.sh")
echo "ROS 2 kisayollari: rnode rbuild rpub rsub rstatus rpull"
