# Source this file (bash) from the clone before any other step:  source setup/env.sh
# Every variable keeps a value you set before sourcing.
#   VLA_ROOT     this clone (code/, test_worlds/, setup/)
#   VLA_NAV      the drone-side repo that setup/build_drone_nav.sh clones, patches and builds
#   VLA_DATA     model weights (not shipped): weights/full_finetune.pt, weights/stock/, huggingface/
#   VLA_LOGS     per-flight logs: runs/<label>/ and launcher/<label>.launcher.out
#   VLA_WEIGHTS  the fine-tuned detector weights the flight loads
#   HF_HOME      Hugging Face cache holding Florence-2-base (read offline at flight time)
_vla_here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export VLA_ROOT="${VLA_ROOT:-$_vla_here}"
export VLA_NAV="${VLA_NAV:-$VLA_ROOT/drone_nav/px4-ros2-drone-nav}"
export VLA_DATA="${VLA_DATA:-$VLA_ROOT/data}"
export VLA_LOGS="${VLA_LOGS:-$VLA_ROOT/logs}"
export VLA_WEIGHTS="${VLA_WEIGHTS:-$VLA_ROOT/model_weights/full_finetune.pt}"
export HF_HOME="${HF_HOME:-$VLA_DATA/huggingface}"
export VLA_VENV_DETECTOR="${VLA_VENV_DETECTOR:-$HOME/venvs/vla-detector-cu126}"
export VLA_VENV_BRAIN="${VLA_VENV_BRAIN:-$HOME/venvs/vla-vlm-cu126}"
mkdir -p "$VLA_DATA/weights" "$VLA_LOGS/runs" "$VLA_LOGS/launcher"
unset _vla_here
# The same venv paths are bind-mounted read-only into the Gazebo container so
# Gazebo Transport, ROS 2 and the GPU consumers share one network namespace.
echo "VLA_ROOT=$VLA_ROOT VLA_NAV=$VLA_NAV VLA_DATA=$VLA_DATA VLA_LOGS=$VLA_LOGS VLA_WEIGHTS=$VLA_WEIGHTS"
