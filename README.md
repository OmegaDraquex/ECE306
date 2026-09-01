# ECE 306: Introduction to Embedded Systems

**North Carolina State University (NCSU)**  
**Author:** Anthony John Bianchi Jr.

This private repository contains coursework, source code, and project files for ECE 306. The assignments focus on embedded systems programming, hardware interfacing, and debugging using the MSP430FR2355 microcontroller and Code Composer Studio (CCS).

## Repository Structure & Version Control

This repository utilizes a branch-based organization strategy. Because each project has its own distinct CCS configuration and codebase, **each project is maintained on a separate branch**. 

To review or run a specific project, fetch and checkout the corresponding branch rather than looking in the `main` branch.

## Development Environment

* **Microcontroller:** Texas Instruments MSP430FR2355
* **IDE:** Code Composer Studio (CCS)
* **Language:** C / Assembly 
* **Linker:** `lnk_msp430fr2355.cmd`

## Project Directory

* **Project 1: Introduction to Code Composer Studio** *(Completed)*
  * **Branch:** `project-1`
  * **Description:** 

* **Project 2: [Project Name]** *(Not Started)*
  * **Branch:** `[branch-name]`
  * **Description:** [Brief description of project requirements and hardware utilized.]

* **Project 3: [Project Name]** *(Not Started)*
  * **Branch:** `[branch-name]`
  * **Description:** [Brief description of project requirements and hardware utilized.]

## Build and Flash Instructions

1. Clone the repository to your local machine.
2. Checkout the branch for the specific project you wish to run:
   `git checkout <branch-name>`
3. Open Code Composer Studio and select your workspace.
4. Import the project: Go to **File** > **Import** > **C/C++** > **CCS Projects**.
5. Browse to the cloned repository directory and select `ProjectFiles`.
6. Click **Finish** to load the `.ccsproject` and `.cproject` settings.
7. Build the active project and launch the Debugger to flash the code to the MSP430.
