# Makefile for teknic_motor_controller
#
# SPDX-FileCopyrightText: Copyright (c) 2025-2026, Jared W. Cook
# SPDX-License-Identifier: GPL-3.0-or-later
# --------------------------------------------------
# ⚙️ Environment Settings
# --------------------------------------------------
SHELL := /bin/bash
.SHELLFLAGS := -O globstar -c
# If V is set to '1' or 'y' on the command line,
# AT will be empty (verbose).  Otherwise, AT will
# contain '@' (quiet by default).  The '?' is a
# conditional assignment operator: it only sets V
# if it hasn't been set externally.
V ?= 0
CONTAINER_RUN_ARGS ?= --rm -it
ifeq ($(V),0)
    AT = @
else
    AT =
endif
# Detect if we are running inside GitHub Actions CI.
# GitHub sets the environment variable GITHUB_ACTIONS=true in workflows.
# We set CI=1 if running in GitHub Actions, otherwise CI=0 for local runs.
ifeq ($(GITHUB_ACTIONS),true)
CI := 1
else
CI := 0
endif
# Detect if we are running inside Cookiecutter (pre/post) hooks.
# Cookiecutter hooks are used to set the environment variable COOKIECUTTER_HOOKS=true.
# We set CC=1 if running in Cookiecutter hooks, otherwise CC=0 for standard runs.
COOKIECUTTER_RENDER_DIR := /tmp/rendered
ifeq ($(COOKIECUTTER_HOOKS),true)
CC := 1
else
CC := 0
endif
# --------------------------------------------------
# 🏗️ CI/CD Functions
# --------------------------------------------------
# Returns true when CI is off and gracefully moves through failed checks.
define run_ci_safe =
( $1 || \
	if [ "$(CI)" != "1" ]; then \
		echo "❌ process finished with error; continuing..."; \
		true; \
	else \
		echo "❌ process finished with error"; \
		exit 1; \
	fi \
)
endef
# cc_or_std:
#   Selects between Cookiecutter hook context and standard execution context.
#
#   If COOKIECUTTER_HOOKS=true, expands to the first argument (Cookiecutter render).
#   Otherwise, expands to the second argument (normal project execution).
#
#   Usage:
#     PROJECT_ROOT := $(call cc_or_std,$(COOKIECUTTER_RENDER_DIR),$(PWD))
cc_or_std = $(if $(filter true,$(COOKIECUTTER_HOOKS)),$(1),$(2))
# --------------------------------------------------
# ⚙️ Build Settings
# --------------------------------------------------
PROJECT_NAME := "teknic_motor_controller"
PROJECT_SLUG := teknic_motor_controller
DESCRIPTION := "ROS 2 interface for the Teknic motor controller."
AUTHOR := "Jared W. Cook"
EMAIL := jcook3701+github@gmail.com
LICENSE := GPL-3.0-or-later
COPYRIGHT := "Copyright (c) 2025-2026, Jared W. Cook"
VERSION := 1.0.0
RELEASE := v$(VERSION)
# --------------------------------------------------
# 🐙 Github Build Settings
# --------------------------------------------------
GITHUB_USER := "jcook3701"
GITHUB_REPO := $(GITHUB_USER)/$(PROJECT_SLUG)
# --------------------------------------------------
# 📁 Build Directories
# --------------------------------------------------
PROJECT_ROOT := $(CURDIR)
SRC_DIR := $(PROJECT_ROOT)/src
TEST_DIR := $(PROJECT_ROOT)/tests
CHANGELOG_DIR := $(PROJECT_ROOT)/changelogs
DOCS_DIR := $(PROJECT_ROOT)/docs
HOOKS_DIR := $(PROJECT_ROOT)/hooks
# --------------------------------------------------
# 🍪 Template Directories
# --------------------------------------------------
COOKIE_DIR := {{ cookiecutter.project_slug }}
COOKIE_MACRO_DIR := $(COOKIE_DIR)/.cookiecutter_includes
RENDERED_COOKIE_DIR := /tmp/rendered
RENDERED_VENV_DIR := $(RENDERED_COOKIE_DIR)/**/.venv
# --------------------------------------------------
# 📄 Build Files
# --------------------------------------------------
CHANGELOG_FILE := $(CHANGELOG_DIR)/CHANGELOG.md
CHANGELOG_RELEASE_FILE := $(CHANGELOG_DIR)/releases/$(RELEASE).md
README_FILE := $(PROJECT_ROOT)/README.md
# --------------------------------------------------
# 🔗 Urls
# --------------------------------------------------
REPO_URL := https://github.com/jcook3701/teknic_motor_controller
GITHUB_IO_URL := https://jcook3701.github.io/teknic_motor_controller
# --------------------------------------------------
# 🐍 Python Settings
# --------------------------------------------------
DEPS := .
DEV_DEPS := .[dev]
DEV_DOCS := .[docs]
# --------------------------------------------------
# 🐍 Python Commands (venv, activate, pip)
# --------------------------------------------------
PYTHON_CMD := python3.11
VENV_DIR := $(PROJECT_ROOT)/.venv
ACTIVATE := source $(VENV_DIR)/bin/activate
PYTHON := $(ACTIVATE) && $(PYTHON_CMD)
# --------------------------------------------------
# 💎 Ruby Settings
# --------------------------------------------------
RUBY_VERSION := 3.3.0
GEMFILE := $(PROJECT_ROOT)/Gemfile
BUNDLE_PATH := $(PROJECT_ROOT)/vendor/bundle
# --------------------------------------------------
# 💎 Ruby Commands (bundler)
# --------------------------------------------------
BUNDLER := bundle
# --------------------------------------------------
# 📦 Packaging (pip)
# --------------------------------------------------
PIP := $(PYTHON) -m pip
# --------------------------------------------------
# 🛠️ Setup (venv, colcon)
# --------------------------------------------------
VENV := $(PYTHON_CMD) -m venv
COLCON := colcon
# --------------------------------------------------
# ⬆️ Upgrader (cookiecutter_project_upgrader)
# --------------------------------------------------
COOKIECUTTER_PROJECT_UPGRADER := $(ACTIVATE) && cookiecutter_project_upgrader
# --------------------------------------------------
# 🐙 Version Control (git, github)
# --------------------------------------------------
GIT := git
GITHUB := gh
# --------------------------------------------------
# Functions
# --------------------------------------------------
# Finds files of a given extension or "*" (all files) under a directory,
# skipping VENV_DIR and template markers like {{ }}.
define get_files_by_extension
	find $(1) -name "$(2)" \
		! -path "$(VENV_DIR)/*" \
		! -path "$(RENDERED_VENV_DIR)/*" \
		! -path "*{{*" \
		! -path "*}}*" \
		! -name "__init__.j2" \
		-print0
endef

JINJA_FILE_LIST := ( \
		$(call get_files_by_extension,$(PROJECT_ROOT),*.j2); \
		$(call get_files_by_extension,$(RENDERED_COOKIE_DIR),*.j2) \
	)
TOML_FILE_LIST := 	( \
		$(call get_files_by_extension,$(PROJECT_ROOT),*.toml); \
		$(call get_files_by_extension,$(RENDERED_COOKIE_DIR),*.toml) \
	)
# --------------------------------------------------
# ⚙️ Phony
# --------------------------------------------------
.PHONY: \
    git-check git-branch github-check github-repo-view \
    pip-install colcon-build \
    git-push github-release \
    venv-create git-init git-remote github-auth \
    colcon-test test-run \
    cookiecutter_project_upgrader-run \
    git-status git-stage git-commit \
    git-tag
# --------------------------------------------------
# ℹ️ Information (git-check, git-branch, github-check, github-repo-view)
# --------------------------------------------------
git-check: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 🔍 Checking Git version..."
	$(AT)$(GIT) --version
	$(AT)echo "✅ Git version check complete!"

git-branch: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 🔍 Identifying current branch..."
	$(AT)$(GIT) rev-parse --abbrev-ref HEAD
	$(AT)echo "✅ Branch identified!"

github-check: ## GitHub’s official command line tool for repository and release management.
	$(AT)echo "Running 🔍 Checking GitHub CLI version..."
	$(AT)$(GITHUB) --version
	$(AT)echo "✅ GitHub CLI version check complete!"

github-repo-view: ## GitHub’s official command line tool for repository and release management.
	$(AT)echo "Running 🌐 Opening GitHub repository in browser..."
	$(AT)$(GITHUB) repo view --web
	$(AT)echo "✅ Repository opened!"
# --------------------------------------------------
# 📦 Packaging (pip-install, colcon-build)
# --------------------------------------------------
pip-install: ## The standard package installer for Python.
	$(AT)echo "Running 📦 Installing project dependencies and development tools..."
	$(AT)$(PIP) install --upgrade pip setuptools wheel && $(PIP) install -e $(DEV_DEPS) && $(PIP) install -e $(DEV_DOCS)
	$(AT)echo "✅ Dependencies installed successfully!"

colcon-build: ## Build the workspace using symlink-install for fast development.
	$(AT)echo "Running 🏗️ Building ROS 2 workspace with Colcon..."
	$(AT)$(COLCON) build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
	$(AT)echo "✅ Colcon build complete!"
# --------------------------------------------------
# 🚀 Release (git-push, github-release)
# --------------------------------------------------
git-push: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 🚀 Pushing tag $(RELEASE) to origin..."
	$(AT)$(GIT) push origin $(RELEASE)
	$(AT)echo "✅ Push complete!"

github-release: ## GitHub’s official command line tool for repository and release management.
	$(AT)echo "Running 🚀 Creating GitHub release for $(RELEASE)..."
	$(AT)$(GITHUB) release create $(RELEASE) --generate-notes
	$(AT)echo "✅ GitHub release created!"
# --------------------------------------------------
# 🛠️ Setup (venv-create, git-init, git-remote, github-auth)
# --------------------------------------------------
venv-create: ## Creation of virtual environments for Python package isolation.
	$(AT)echo "Running 🐍 Creating Python virtual environment..."
	$(AT)$(VENV) $(VENV_DIR)
	$(AT)echo "✅ Virtual environment created successfully!"

git-init: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 📁 Initializing new Git repository..."
	$(AT)if [ ! -e .git ]; then $(GIT) init -b main && $(GIT) add --all && $(GIT) commit -m 'chore(init): initial commit'; fi
	$(AT)echo "✅ Repository initialized!"

git-remote: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 🌐 Adding remote origin..."
	$(AT)$(GIT) remote add origin https://github.com/jcook3701/teknic_motor_controller.git
	$(AT)echo "✅ Remote added!"

github-auth: ## GitHub’s official command line tool for repository and release management.
	$(AT)echo "Running 🔐 Checking GitHub authentication status..."
	$(AT)$(GITHUB) auth status
	$(AT)echo "✅ Authentication check complete!"
# --------------------------------------------------
# 🧪 Testing (colcon-test)
# --------------------------------------------------
colcon-test: colcon-build ## Run tests for all packages in the workspace.
	$(AT)echo "Running 🧪 Running ROS 2 workspace tests with Colcon..."
	$(AT)$(COLCON) test --event-handlers console_direct+ --return-code-on-test-failure
	$(AT)echo "✅ Colcon tests complete!"

test-run: colcon-test ## Run all Testing run tasks.
# --------------------------------------------------
# ⬆️ Upgrader (cookiecutter_project_upgrader-run)
# --------------------------------------------------
cookiecutter_project_upgrader-run: ## Syncs the project with the latest version of its parent template.
	$(AT)echo "Running 🍪 Upgrading project from initial cookiecutter template..."
	$(AT)$(COOKIECUTTER_PROJECT_UPGRADER) --context-file $(DOCS_DIR)/cookiecutter_input.json --upgrade-branch main --merge-now false --push-template-branch-changes false
	$(AT)echo "✅ Finished project upgrade!"
# --------------------------------------------------
# 🐙 Version Control (git-status, git-stage, git-commit)
# --------------------------------------------------
git-status: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 🔍 Checking repository status..."
	$(AT)$(GIT) status
	$(AT)echo "✅ Status check complete!"

git-stage: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 📥 Staging all changes..."
	$(AT)$(GIT) add -A
	$(AT)echo "✅ Changes staged!"

git-commit: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 💾 Committing initial project structure..."
	$(AT)$(GIT) commit -m 'chore(init): initial commit'
	$(AT)echo "✅ Initial commit created!"
# --------------------------------------------------
# 🔖 Versioning (git-tag)
# --------------------------------------------------
git-tag: ## Distributed version control system for tracking changes in source code.
	$(AT)echo "Running 🔖 Creating Git tag for $(RELEASE)..."
	$(AT)$(GIT) tag -a $(RELEASE) -m 'Release $(RELEASE)'
	$(AT)echo "✅ Git tag created!"

    # --------------------------------------------------
# Compatibility targets (existing CI, hooks and project commands)
# --------------------------------------------------
.DEFAULT_GOAL := all
.PHONY: all venv python-install pre-commit pre-release list-folders
list-folders:
	$(AT)printf "src: %s\nTests: %s\n" "$(SRC_DIR)" "$(TEST_DIR)"
.PHONY: git-dependency-check
git-dependency-check: git-check
.PHONY: gh-dependency-check
gh-dependency-check: github-check
venv: venv-create
pip-install: venv-create
python-install: pip-install
.PHONY: project-upgrade
project-upgrade: cookiecutter_project_upgrader-run
.PHONY: test
test: test-run
.PHONY: git-release release
git-release:
	$(AT)echo "Use the approved Publish GitHub Release workflow on main."
	$(AT)false

release: release-plan
.PHONY: release-plan package-source release-prepare
release-plan:
	$(AT)python3 scripts/release_plan.py --baseline "$$RELEASE_BASELINE" \
		--published-version "$$PUBLISHED_VERSION" --current-version "$(VERSION)"
release-prepare:
	$(AT)test -n "$$RELEASE_OUTPUT"
	$(AT)$(PYTHON) scripts/release_prepare.py --baseline "$$RELEASE_BASELINE" \
		--published-version "$$PUBLISHED_VERSION" --current-version "$(VERSION)" \
		--output "$$RELEASE_OUTPUT"

package-source:
	$(AT)test -n "$$RELEASE_OUTPUT"
	$(AT)python3 scripts/release_plan.py --current-version "$(VERSION)" \
		--package-dir "$$RELEASE_OUTPUT"
# Keep setup and checks sequential even when make is invoked with -j.
all: python-install
	$(AT)$(MAKE) test
pre-commit:
	$(AT)$(MAKE) test
pre-release:
	$(AT)$(MAKE) clean
	$(AT)$(MAKE) python-install
	$(AT)$(MAKE) pre-commit



# --------------------------------------------------
# 🧹 Clean artifacts
# --------------------------------------------------
clean-docs:
	$(AT)echo "🧹 Cleaning documentation artifacts..."
	$(AT)echo "✅ Cleaned documentation artifacts..."

clean-build:
	$(AT)echo "🧹 Cleaning build artifacts..."
	$(AT)rm -rf build dist *.egg-info
	$(AT)for dir in "$(SRC_DIR)" "$(TEST_DIR)"; do if [ -d "$$dir" ]; then find "$$dir" -name "__pycache__" -type d -exec rm -rf {} +; fi; done
	$(AT)-[ -d "$(VENV_DIR)" ] && rm -r $(VENV_DIR)
	$(AT)echo "🧹 Cleaned build artifacts."

clean: clean-docs clean-build
# --------------------------------------------------
# ⚙️ Version
# --------------------------------------------------
version: ## Show project and tool versions.
	$(AT)echo "$(PROJECT_NAME)"
	$(AT)echo "  author: $(AUTHOR)"
	$(AT)echo "  version: $(VERSION)"
	$(AT)echo "  tools:"
	$(AT)echo -n "  - pip (install): " && $(PIP) --version
	$(AT)echo -n "  - Virtual Environment (create): " && $(VENV) --version
	$(AT)echo -n "  - Colcon Build: " && $(COLCON) --version
	$(AT)echo -n "  - Project Upgrader (run): " && $(COOKIECUTTER_PROJECT_UPGRADER) --version
	$(AT)echo -n "  - Git (check): " && $(GIT) --version
	$(AT)echo -n "  - GitHub CLI (check): " && $(GITHUB) --version
# --------------------------------------------------
# ❓ Help
# --------------------------------------------------
help: ## Show this help message.
	$(AT)printf "📦 \033[1m%s Makefile\033[0m\n\n" "$(PROJECT_NAME)"
	$(AT)grep -E '^[a-zA-Z_-]+:.*?## .*$$' $(MAKEFILE_LIST) | sort | awk 'BEGIN {FS = ":.*?## "}; {printf "  \033[36m%-30s\033[0m %s\n", $$1, $$2}'
	$(AT)printf "\n\033[1mOptions:\033[0m\n"
	$(AT)printf "  \033[36m%-30s\033[0m %s\n" "V=1" "Enable verbose output (show all commands)"
	$(AT)printf "  \033[36m%-30s\033[0m %s\n" "make -s" "Run completely silently (suppress output)"
