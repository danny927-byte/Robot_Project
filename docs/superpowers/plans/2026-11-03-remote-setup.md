# Remote Robotics Workspace Implementation Plan

> **For agentic workers:** Execute this small setup sequentially in the current session. No parallel agents are needed.

**Goal:** Prepare Desktop/Robot_Project for Git-managed Mac-to-Linux remote development.
**Architecture:** Mac edits the server workspace over SSH. Linux runs ROS 2/Gazebo. GitHub stores the source history; connection details remain local.
**Tech Stack:** Git, Bash, VS Code Remote SSH; ROS 2/Gazebo version pending server inventory.
**Spec:** ../../architecture.md and the user's approved remote development workflow in this chat.

## Constraints

Server details are explicitly undecided. No remote login, package installation, GitHub publication, or generated robot functionality is claimed.
Target folder is /Users/zaeyong/Desktop/Robot_Project. All mutations there require the host filesystem permission mechanism.

## Steps

- [x] Prepare README, docs, workspace, ignore rules and source/data placeholders.
- [x] Add read-only local/Linux inventory scripts and SSH template.
- [x] Validate Bash syntax, JSON, Markdown local links, ignore rules and expected Linux-only rejection on Mac.
- [x] Copy the reviewed files to the target folder, initialize main, verify final contents, and report remaining server/GitHub steps.

## Review focus

Do not mistake SSH for a GUI connection. Do not imply CPU inference proves camera rendering. Keep map assets trackable. Preserve any existing target files. Do not invent server or GitHub addresses.
