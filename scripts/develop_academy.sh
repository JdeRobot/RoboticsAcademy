#!/bin/bash

# Initialize variables with default values
ram_version="https://github.com/JdeRobot/RoboticsApplicationManager.git"
branch="lyrical-devel"
radi_version="lyrical"
gpu_mode="false"
nvidia="false"
engine="docker"
compose_file="dev_lyrical_cpu"

# Function to display help message
show_help() {
  echo "Options:"
  echo "  -r  Specify the RAM version repository URL (default: https://github.com/JdeRobot/RoboticsApplicationManager.git)"
  echo "  -b  Specify the branch of RAM (default: lyrical-devel)"
  echo "  -i  Specify the ROS2 version (default: lyrical)"
  echo "  -g  Enable GPU mode (default: false)"
  echo "  -n  Enable Nvidia support (default: false)"
  echo "  -p  Use rootless Podman instead of Docker (requires -n for GPU)"
  echo "  -h  Display this help message"
}

# Function to clean up the containers
cleanup() {
  echo "Cleaning up..."
  if [ "$engine" = "podman" ]; then
    # Silence the errors for containers podman-compose already removed
    $compose_cmd down 2>/dev/null
  elif [ "$nvidia" = "true" ]; then
    $compose_cmd --compatibility down
  else
    $compose_cmd down
  fi
  rm docker-compose.yaml
  rm react_frontend/checksum.txt

  exit 0
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -r) 
            ram_version="$2"
            shift 2
            ;;
        -b)
            branch="$2"
            shift 2
            ;;
        -i)
            radi_version="$2"
            shift 2
            ;;
        -g)
            gpu_mode="true"
            shift 1
            ;;
        -n)
            nvidia="true"
            shift 1
            ;;
        -p)
            engine="podman"
            shift 1
            ;;
        -h | --help) # display Help
            show_help
            exit 0
            ;;
        *)
            echo "Invalid Option: $1"
            show_help
            exit 1
            ;;
   esac
done

# Set the compose command based on the engine
if [ "$engine" = "podman" ]; then
  compose_cmd="podman-compose -p roboticsacademy"
else
  compose_cmd="docker compose"
fi

# Preflight checks
preflight_checks() {
  # Podman checks: rootless, binaries and CDI spec
  if [ "$engine" = "podman" ]; then
    if [ "$(id -u)" -eq 0 ]; then
      echo "Error: Rootless Podman must be run without sudo. Execute the script as a standard user."
      exit 1
    fi

    for binary in podman podman-compose; do
      if ! command -v "$binary" &> /dev/null; then
        echo "Error: $binary is not installed or not in PATH."
        exit 1
      fi
    done

    if [ "$gpu_mode" = "true" ]; then
      echo "Error: Podman GPU acceleration requires NVIDIA CDI. Use -p -n instead of -p -g."
      exit 1
    fi

    # A CDI spec is needed to resolve the nvidia.com/gpu device
    if [ "$nvidia" = "true" ]; then
      if ! compgen -G "/var/run/cdi/*.yaml" > /dev/null && \
         ! compgen -G "/var/run/cdi/*.json" > /dev/null && \
         ! compgen -G "/etc/cdi/*.yaml"     > /dev/null && \
         ! compgen -G "/etc/cdi/*.json"     > /dev/null; then
        echo "Error: No CDI spec found in /var/run/cdi or /etc/cdi."
        echo "Generate one with: sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml"
        exit 1
      fi
    fi

    # Podman has no daemon, skip the docker checks
    return
  fi

  if ! command -v docker &> /dev/null; then
    echo "Error: Docker is not installed or not in PATH. Please install Docker first."
    echo "See: https://docs.docker.com/engine/install/"
    exit 1
  fi

  if ! docker compose version &> /dev/null; then
    echo "Error: Docker Compose V2 is not installed."
    echo "See: https://docs.docker.com/compose/install/"
    exit 1
  fi

  if ! docker info &> /dev/null; then
    echo "Error: Docker daemon is not running. Please start Docker."
    exit 1
  fi
}

preflight_checks

# Set up trap to catch interrupt signal (Ctrl+C) and execute cleanup function
trap 'cleanup' INT

echo "RAM src: $ram_version"
echo "RAM branch: $branch"
echo "RoboticsBackend version: $radi_version"

# Clone the desired RAM fork and branch
if ! [ -d src ]; then
  git clone "$ram_version" -b "$branch" src;
  chown -R $(id -u):$(id -g) src/
fi

# Prepare nvm
export NVM_DIR=$HOME/.nvm
[ -s "$NVM_DIR/nvm.sh" ] && source "$NVM_DIR/nvm.sh"
if ! command -v nvm &> /dev/null; then
  curl -o- https://raw.githubusercontent.com/nvm-sh/nvm/v0.39.7/install.sh | bash
  export NVM_DIR=$HOME/.nvm
  [ -s "$NVM_DIR/nvm.sh" ] && source "$NVM_DIR/nvm.sh"
fi

# Activate Node.js 24 before installing global npm packages like yarn
if ! nvm install 24 || ! nvm use 24; then
  echo "Error: Failed to install or activate Node.js 24 via nvm."
  exit 1
fi

# Prepare yarn 
if ! command -v yarn &> /dev/null; then
  echo "Yarn is not installed. Installing Yarn..."
  
  # Check if npm exists or not
  if command -v npm &> /dev/null; then
    if ! npm install --global yarn; then
      echo "Error: Failed to install Yarn with npm."
      exit 1
    fi
  else
    echo "npm is not installed. Installing Node.js and npm first..."
    
    # Detect OS and install npm and node.js accordingly
    if [[ "$OSTYPE" == "linux-gnu"* ]]; then
      curl -fsSL https://deb.nodesource.com/setup_24.x | sudo -E bash -
      sudo apt-get install -y nodejs
    elif [[ "$OSTYPE" == "darwin"* ]]; then
      if command -v brew &> /dev/null; then
        brew install node
      else
        echo "Homebrew not found. Please install Yarn manually: https://yarnpkg.com/getting-started/install"
        exit 1
      fi
    else
      echo "Unsupported OS. Please install Yarn manually: https://yarnpkg.com/getting-started/install"
      exit 1
    fi
    
    if ! npm install --global yarn; then
      echo "Error: Failed to install Yarn with npm."
      exit 1
    fi
  fi
  echo "Yarn installed successfully."
else
  echo "Yarn is already installed."
fi

# Prepare the commons zip file
cd common
cd console_interfaces
zip -r ../common.zip console_interfaces/
cd ..
cd gui_interfaces
zip -r -u ../common.zip gui_interfaces/
cd ..
cd hal_interfaces
zip -r -u ../common.zip hal_interfaces/
cd ../..
mv common/common.zip react_frontend/src/common.zip

# Prepare the frontend
# Checking if the frontend needs compilation
cd react_frontend/
DIRECTORY_TO_MONITOR="."

new_checksum=$(find "$DIRECTORY_TO_MONITOR" \( -path "*/node_modules" -o \
            -path "*/__pycache__" -o \
            -path "*/migrations" -o \
            -name "yarn.lock" -o \
            -name "checksum.txt" \) -prune \
            -o -type f -exec md5sum {} + | \
            sort | \
            md5sum | \
            awk '{print $1}')

existing_checksum_file="$DIRECTORY_TO_MONITOR/checksum.txt"

if [ -f "$existing_checksum_file" ]; then
    existing_checksum=$(cat "$existing_checksum_file")
    if [ "$existing_checksum" != "$new_checksum" ]; then
        echo "$new_checksum" > "$existing_checksum_file"
        yarn install 
        yarn dev &
        sleep 10
    else
        echo "No Compilation needed"
    fi
else
    echo "$new_checksum" > "$existing_checksum_file"
    yarn install 
    yarn dev &
    sleep 10
fi

cd ..

# Prepare the compose file
if [ "$gpu_mode" = "true" ]; then
  compose_file="dev_lyrical_gpu"
fi
if [ "$nvidia" = "true" ]; then
  if [ "$engine" = "podman" ]; then
    compose_file="dev_lyrical_podman_nvidia"
  else
    compose_file="dev_lyrical_nvidia"
  fi
fi
cp compose_cfg/$compose_file.yaml docker-compose.yaml

# Proceed with compose commands (--compatibility only applies to docker nvidia)
if [ "$engine" = "podman" ]; then
  $compose_cmd up
elif [ "$nvidia" = "true" ]; then
  $compose_cmd --compatibility up
else
  $compose_cmd up
fi

cleanup
