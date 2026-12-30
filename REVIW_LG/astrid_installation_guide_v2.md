# Part 1 — Installation: SHAPE, Ollama, and ASTRID on an NVIDIA Jetson

## Goal

Install SHAPE with "blocks from a node" along with the three required services (`tactigon-shapes`, `ollama`, and `astrid-node`) and build the test nodes (`example-node` and `ros-camera-tracking`) on a Jetson that does not have SHAPE yet.

Do the steps in order. After each step there is a **check**. If a check fails, stop and report it (see **Report** in Part 2).

## State of this guide

| Part | Tried on | 
| ----- | ----- | 
| Text node and camera, with Ministral 3 on the GPU | One Jetson reComputer Orin NX 16 GB that already had SHAPE, on 30 December | 
| Patch, Compose file merge, the ASTRID node and the text chain | A clean clone on a Linux PC, with a fake model and without Docker | 
| **These steps, from a board without SHAPE** | **Not tried yet. You are the first.** | 

## Resources

* Jetson Orin with 16 GB and JetPack 6, Docker, Docker Compose, and the NVIDIA container runtime.

* Internet access and read access to `TactigonTeam/astrid-distill`.

* Free disk: we did not measure the total. Keep at least 30 GB free (estimate). The model alone is 6 GB.

* A USB camera (ours: AUKEY PC-LM1), if you plan to run the camera tests in Part 2.

SHAPE and the camera page have **no password**. Use a network you trust. Run every command in a terminal on the Jetson.

## If SHAPE is already installed on the board

Do **not** run the steps as they are inside or over your installation. This variant builds a separate copy next to it; your SHAPE, its programs, and its folder are not changed. **Not tried yet in this form.**

* **Step 0:** an existing `tactigon-shapes` is expected. No container may be called `astrid-shape`, `astrid-camera`, `astrid-example-node`, `astrid-lab-ollama`, or `astrid-lab-node`. You need more disk, because SHAPE is built again.

* **Step 1:** use a new folder `~/astrid-jetson`. After `READY`, run this once, then continue with Step 2:

```
cd ~/astrid-jetson/Tactigon-Shape && cp ../astrid-distill/esempi/09-shape-jetson/compose.existing.yml . && echo 'COMPOSE_FILE=compose.existing.yml' >> .env && docker compose config --quiet && docker compose config --services

```

**Check:** five services are listed. From now on every `docker compose` command in both parts uses this file.

* **Step 3:** use port `5130` instead of `5123`.

* The model is downloaded again, in a separate volume.

## Step 0 — Check the board *(original Step 0)*

```
head -n1 /etc/nv_tegra_release; docker compose version; docker info --format '{{json .Runtimes}}'; df -h /; ls /dev/video*; docker ps -a --format '{{.Names}}'

```

**Check:** the release starts with `# R36` (JetPack 6); the runtimes contain `nvidia`; `/dev/video0` exists (needed only for the camera test); no container is already called `tactigon-shapes`, `ros-camera-tracking`, or `astrid-ollama`.
If Docker says "permission denied", run `sudo usermod -aG docker $USER`, log out, and log in again.

## Step 1 — Get the code *(original Step 1)*

```
mkdir -p ~/astrid-jetson/memory && cd ~/astrid-jetson && git clone https://github.com/TactigonTeam/Tactigon-Shape.git && git clone https://github.com/TactigonTeam/astrid-distill.git

```

```
cd ~/astrid-jetson/astrid-distill && git worktree add --detach ../astrid-code 8a662e6 && cd ../Tactigon-Shape && git checkout b3a9bcb && git apply ../astrid-distill/esempi/09-shape-jetson/shape-tct140.patch && cp ../astrid-distill/esempi/09-shape-jetson/docker-compose.override.yml . && docker compose config --quiet && echo READY

```

**Check:** the last line is `READY`. Warnings about "trailing whitespace" are harmless.
We use SHAPE commit `b3a9bcb`, not the newest one: the patch was made and tried on it.

## Step 2 — Build *(original Step 2)*

This downloads a lot and can take a long time.

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose build tactigon-shapes ros-camera-tracking example-node astrid-node && echo BUILT

```

**Check:** the last line is `BUILT`. Some libraries are not pinned by SHAPE, so you may get newer versions than ours.

## Step 3 — Start SHAPE (`tactigon-shapes`) *(original Step 3, SHAPE part)*

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose up -d tactigon-shapes && sleep 20 && curl -s -L -o /dev/null -w 'SHAPE %{http_code}\n' http://127.0.0.1:5123/

```

*(If using the existing-SHAPE variant, use port `5130` instead of `5123`.)*

**Check:** `SHAPE 200`.

## Step 4 — Start Ollama and pull the model on the GPU (`ollama`) *(original Step 5)*

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose up -d ollama && sleep 10 && docker compose exec ollama ollama pull ministral-3:latest

```

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose exec ollama ollama run ministral-3:latest --verbose "Reply only: ok" && docker compose exec ollama ollama ps

```

**Check:** the `PROCESSOR` column says `100% GPU`. On our board: 5.7 GB in memory, about 15 s to load.

## Step 5 — Start the ASTRID node (`astrid`) *(original Step 6)*

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose up -d astrid-node && sleep 10 && docker compose logs astrid-node | tail -3

```

**Check:** `ASSISTANT READY ['camera_tracking', 'example_node', 'test_node']`.

`~/astrid-jetson/memory` contains the node's private key. Do not copy it into git, chat, or a shared drive.

# Part 2 — Testing: Simple ROS 2 Node, Then Camera

## Prerequisites

The three core services from Part 1 must be installed, running, and passing their checks:

* `tactigon-shapes`

* `ollama`

* `astrid`

For the camera tests (Tests 4 and 5), you also need a connected USB camera (ours: AUKEY PC-LM1) and the marker `esempi/09-shape-jetson/marker_7.png` (ArUco 4x4_50, ID 7) on paper or on a phone screen.

*(If you used the existing-SHAPE variant, use port `5130` instead of `5123` in Test 3.)*

Run every command in a terminal on the Jetson. If a check fails, stop and report it (see **Report**).

## Test 1 — Start the simple node *(original Step 3, node part)*

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose up -d example-node && sleep 20 && docker compose logs example-node | tail -3

```

**Check:** `Listening on topic: example_subscription`.

## Test 2 — SHAPE and the node talk over ROS 2 *(original Step 4)*

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose exec tactigon-shapes bash -c "source /opt/vulcanexus/jazzy/setup.bash; (timeout 25 ros2 topic echo --once /example_publish &); sleep 5; timeout 15 ros2 topic pub --once -w 1 /example_subscription std_msgs/msg/String '{data: ciao}'; sleep 5"

```

**Check:** the output contains `data: 'Echo: ciao'`.

## Test 3 — Blocks in words: simple node *(original Step 7)*

1. Find the board address with `hostname -I`. On your computer open `http://BOARD_ADDRESS:5123` (replace `BOARD_ADDRESS` with the first address shown; use `5130` if using the existing-SHAPE variant). The pages are in Italian.

2. Press **Blocchi da un nodo**.

3. Write `voglio mandare un testo al nodo di esempio e ricevere la risposta` and press **Chiedi**.

4. Two blocks appear. Press **Sì, mettili nel menu**, then **Provalo**.

**Check:** a program "Prova example_node" runs and its window shows `DEBUG: Echo: ciao` again and again. Stop it with the blue switch next to its name.

## Test 4 — Camera stream *(original Step 8)*

*(If SHAPE was already installed on the board, only one program can use the camera—stop yours first: `docker stop ros-camera-tracking`.)*

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose up -d ros-camera-tracking && sleep 20 && curl -s -m 5 -o /dev/null -w '%{size_download}\n' 'http://127.0.0.1:8081/stream?topic=/camera_tracking/image'

```

**Check:** a large number (ours: about 3,800,000). A very small number (ours: 22) means no images: run `docker compose restart ros-camera-tracking` and repeat the command. We had this once; we do not know the cause.

Then open `http://BOARD_ADDRESS:8081/stream_viewer?topic=/camera_tracking/image`.

**Check:** you see the camera. The video can take some seconds to appear.

## Test 5 — Blocks in words: camera *(original Step 9)*

1. Put the marker in front of the camera, flat, with the white border visible.

2. In **Blocchi da un nodo** write `con camera_tracking, quando vedi un marker metti in una variabile numero e coordinate` and press **Chiedi**.

3. Press **Sì, mettili nel menu**, then **Provalo**.

**Check:** every few seconds the program window shows a line like `DEBUG: id=7 p1_x=160 p1_y=109 p2_x=329 p2_y=93 ...`. Move the marker: the numbers change.

Keep the name `camera_tracking` in the sentence. Without it, Ministral 3 once listed the nodes instead.

## Stop

```
cd ~/astrid-jetson/Tactigon-Shape && docker compose stop tactigon-shapes ros-camera-tracking example-node astrid-node ollama

```

*(If SHAPE was already installed on the board, start your original camera node again after stopping: `docker start ros-camera-tracking`.)*

## Report

For each original step from 0 to 9 write PASS or FAIL:

* **Part 1 (Installation):** original Steps 0, 1, 2, 3 (`tactigon-shapes`), 5 (`ollama`), and 6 (`astrid-node`).

* **Part 2 (Testing):** original Steps 3 (`example-node`), 4, 7, 8, and 9.

For a FAIL, add the command and the last 20 lines of its output, or of `docker compose logs --tail 20 SERVICE_NAME`. Add the board model, the JetPack release, and the camera model. Do not send passwords, addresses of your network, or the `memory` folder.

## Limits

Not tried: finger pointing, several markers, an action only for marker 7, the robot arm, a board without a desktop. No independent review.