# NX 经 D1M-A/B 跳转使用本机 Clash

2026-10-23 在 D1M-B / NX-B 上实验。未连接或操作使用中的 D1M-A；
A 的命令根据相同拓扑提供，尚未实测。没有修改 NX 网络配置、时间或应用配置，
没有重启或修改现有 `nx-net-proxy.service`。实验隧道和独立代理在验证后关闭。

## 结论与地址

| 设备组 | D1M 公网 SSH 入口 | 对应 NX（经所属 D1M 跳转） |
| --- | --- | --- |
| A | `cat@47.99.202.196:20004` | `robot@192.168.168.100:22` |
| B | `cat@121.41.75.74:20007` | `robot@192.168.168.100:22` |

两个 NX 地址相同，但位于不同设备网络中。D1M 的内网地址均按
`192.168.168.111` 使用。本机指运行 Clash、能访问 `127.0.0.1:7897` 的开发机或容器。
本机、SSH 隧道和 Clash 必须持续在线。

原说明 [d1m_b_proxy_via_ssh.md](d1m_b_proxy_via_ssh.md) 的隧道只让
**D1M 自己的** `127.0.0.1:17897` 可用。NX 的 `127.0.0.1` 指 NX 自己，
不能通过设置 NX 代理为 `127.0.0.1:17897` 自动访问 D1M 的端口。
改为 `192.168.168.111:17897` 也不可行，因为原隧道只绑定 D1M 回环地址。

现有 `nx-net-proxy` 的 `192.168.168.111:18080` 是另一个代理：
它默认直接使用 D1M 网络连接目标，不会因为登录 shell 中设置了
`http_proxy/https_proxy` 就自动串联本机 Clash。systemd 服务也不继承 SSH shell 的临时变量。

| 场景 | 建议 |
| --- | --- |
| NX 临时下载、pip/git/curl | 方案一：反向隧道直接终止在 NX，现有服务不动 |
| NX 应用已经固定使用 `192.168.168.111:18080` | 方案二：给 D1M 代理显式配置上游，保持应用代理地址不变 |

两种方案都是 HTTP/HTTPS 代理，不提供 UDP、ping 或整机透明联网。

## 方案一：通过跳板直接建立 NX 的反向隧道

```text
NX 127.0.0.1:17897
    → SSH 反向隧道（通过所属 D1M 跳转）
    → 开发机 127.0.0.1:7897
    → Clash → 外网
```

先在本机检查 Clash；不要在 D1M/NX 中执行下面这条本机检查：

```bash
curl --noproxy '' -x http://127.0.0.1:7897 -I --max-time 20 https://www.google.com
```

在同一台本机另开终端，选择目标执行一条，保持终端打开。
按提示输入跳板及 NX 密码。`HostKeyAlias` 将两个同地址 NX 的主机密钥分别保存，
首次连接仍需核对主机指纹。

```bash
# NX-B：已实测
ssh -N -T \
  -J cat@121.41.75.74:20007 \
  -o HostKeyAlias=nx-b \
  -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=30 -o ServerAliveCountMax=3 \
  -R 127.0.0.1:17897:127.0.0.1:7897 \
  robot@192.168.168.100

# NX-A：同样原理，未在使用中的 A 上实验
ssh -N -T \
  -J cat@47.99.202.196:20004 \
  -o HostKeyAlias=nx-a \
  -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=30 -o ServerAliveCountMax=3 \
  -R 127.0.0.1:17897:127.0.0.1:7897 \
  robot@192.168.168.100
```

不需要事先建立到 D1M `17897` 的另一条隧道。这里 `-R` 的监听端在最终登录的 NX，
目标 `127.0.0.1:7897` 在运行 SSH 客户端的本机；D1M 仅转发 SSH 连接。
D1M 与 NX 的回环端口互不冲突，A、B 各自的 NX `17897` 也互不冲突。
如果目标 NX 的端口已经占用，先验证既有代理，或把该 NX 的端口改为未占用值。

另一个本机终端登录 NX-B（A 则换跳板和 HostKeyAlias）：

```bash
ssh -J cat@121.41.75.74:20007 -o HostKeyAlias=nx-b robot@192.168.168.100
```

以下在 **NX** 执行：

```bash
curl --noproxy '' -x http://127.0.0.1:17897 -I --max-time 20 https://www.google.com

# 仅当前 shell 中支持代理的程序
export http_proxy=http://127.0.0.1:17897
export https_proxy=http://127.0.0.1:17897

# sudo 可能过滤变量，APT 按命令指定
sudo apt-get \
  -o Acquire::http::Proxy=http://127.0.0.1:17897 \
  -o Acquire::https::Proxy=http://127.0.0.1:17897 \
  update
```

无需 sudo 建隧道，无需改 NX IP、路由、DNS、`.bashrc` 或系统服务。
现有应用若固定使用 `192.168.168.111:18080`，不会自动切到这个新代理；
终端变量也不会改变已运行的应用。不要为实验去修改 robot-launch 或导航配置。

在本机隧道终端按 Ctrl+C 即可撤销。关闭 NX 使用代理的终端；
如果原代理变量为空，也可 `unset http_proxy https_proxy`。
隧道没有配置为自启，断线后需手动重新连接。

## 方案二：现有 nx-net-proxy 显式串联 D1M 的 SSH 上游

```text
NX → D1M 192.168.168.111:18080（nx-net-proxy）
   → D1M 127.0.0.1:17897（SSH -R）
   → 本机 127.0.0.1:7897（Clash）→ 外网
```

先按原文从本机建立到所属 D1M 的反向隧道。B 的命令为：

```bash
ssh -N -T -p 20007 \
  -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=30 -o ServerAliveCountMax=3 \
  -R 127.0.0.1:17897:127.0.0.1:7897 cat@121.41.75.74
```

A 则用 `-p 20004 cat@47.99.202.196`。不要重复占用已有的同端口隧道。

proxy.py 2.4.10 内置 `ProxyPoolPlugin` 可显式配置上游。实际长期部署时，
需给 `~/Scripts/nx-net-proxy/run.sh` 的现有启动参数添加该插件及上游参数，
保留原有监听地址、端口及白名单：

```bash
--plugins proxy.plugin.FilterByClientIpPlugin proxy.plugin.ProxyPoolPlugin \
--proxy-pool http://127.0.0.1:17897 \
```

白名单过滤插件应位于上游插件前面。该插件对请求中直接写出的私有 IP 会直连；
本实验验证的是公网域名。它不是整机代理，也不是根据所有域名自动选择直连的规则引擎。

**本次没有修改实际的 run.sh，也没有重启现有 18080 服务。**
为避免打断已运行应用，仅在 B 用独立端口 `18082` 验证，前台命令如下：

```bash
# 在 D1M-B 执行；上面的 D1M 反向隧道需保持在线
env PYTHONPATH=/home/cat/Scripts/nx-net-proxy/lib \
  /usr/bin/python3 -m proxy \
  --hostname 192.168.168.111 --port 18082 \
  --threaded --num-workers 1 --num-acceptors 1 \
  --plugins proxy.plugin.FilterByClientIpPlugin proxy.plugin.ProxyPoolPlugin \
  --filtered-client-ips-mode whitelist \
  --filtered-client-ips 192.168.168.100,192.168.168.111 \
  --proxy-pool http://127.0.0.1:17897 \
  --data-dir /home/cat/Scripts/nx-net-proxy/data \
  --cache-dir /home/cat/Scripts/nx-net-proxy/cache
```

NX 测试时用 `-x http://192.168.168.111:18082`，两个实验终端 Ctrl+C 后撤销。

如果后续将上游配置正式加入现有服务，需备份 run.sh，并同步
`/home/jazzy/drive_ws/src/nav_bridge/d1_max/nx-net-proxy/` 中的备份，再在允许的维护时段
重启对应服务。此时 NX 应用继续使用原 `18080`，但隧道或 Clash 断开后，
经上游的公网请求会失败，不会自动恢复成原直连出口。
`nx-net-proxy` 的开机自启不会替代本机 SSH 隧道，二者生命周期不同。

## B 实测结果与 HTTPS 时间问题

| 测试 | 结果 |
| --- | --- |
| 原 NX → D1M `18080` → Google HTTPS | 本次测试 CONNECT 超时 |
| 方案一：NX `127.0.0.1:17897` → Google HTTP generate_204 | HTTP 204 |
| 方案一：NX → Ubuntu jammy Release（HTTP） | HTTP 200 |
| 方案一：NX → Google/百度 HTTPS | 到达 TLS 校验，curl 报证书尚未生效 |
| 方案二：NX → D1M `18082` → SSH 上游 → Google HTTP | HTTP 204 |
| 方案二：D1M → `18082` → 百度/Google HTTPS | HTTP 200 / 302 |
| 方案二：NX OpenSSL，指定当日校验时间 | TLSv1.3；域名校验通过；Verify return code: 0 |

部分上游请求曾超时，重试后成功；这些是测试时的结果，不保证所有目标持续可用。

NX-B 实际时间为 **2026-02-24**，与实验当天 **2026-10-23** 不符。
`timedatectl` 虽显示 synchronized=yes / NTP active，但实际日期仍错，不能仅凭此状态判断时间正确。
HTTPS 的常规 curl 请求因此报 `SSL certificate problem: certificate is not yet valid`。
这独立于代理链路；两种代理方案都不能修复系统时间。

为了区分链路与时间问题，本次没有改 NX 时间，没有使用 `curl -k`。
仅给 OpenSSL 单次验证指定本机当前时间戳（如下数值对应本次实验，后续必须更新），
保持证书链与主机名校验开启，得到 `Verification: OK` 和 `Verify return code: 0 (ok)`：

```bash
# 在 NX-B；仅实验时 18082 存在。1792746623 是本次校验时刻，不可长期沿用。
timeout 20 openssl s_client \
  -proxy 192.168.168.111:18082 \
  -connect www.google.com:443 -servername www.google.com \
  -verify_hostname www.google.com -verify_return_error \
  -attime 1792746623 < /dev/null
```

正式使用 HTTPS 前需另行查清并修正 NX-B 的授时来源和 RTC；
普通应用不会继承 OpenSSL 命令的 `-attime`。不要通过关闭 TLS 校验解决日期错误。

测试前后 NX-B 路由及 `/etc/resolv.conf` 摘要一致；D1M-B 原代理服务仍运行，
配置未改，A 未操作。实验用 `17897` 隧道与 `18082` 代理已在结束后关闭。
