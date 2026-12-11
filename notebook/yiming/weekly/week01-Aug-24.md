# Week 1 - Aug 24-30, 2026

## Aug 27 - Initial Project Proposal: Automated 2D Material Flake Detection System

**Contributors:** Haoran Gao, Chris Shan, and Yiming Niu  
**Course milestone:** Initial Web Board Post  
**Original submission:** [Automated 2D Material Flake Detection System](https://courses.grainger.illinois.edu/ece445/pace/view-topic.asp?id=79843)  
**Status:** This project idea was later discontinued.

### Objective

Our first project proposal was an automated microscopy system for locating thin two-dimensional material flakes on a sample. The initial post established the problem we intended to address during the semester, outlined the system we planned to investigate and build, and defined the criteria we would use at the end of the project to evaluate whether the implementation was successful.

### Problem statement

Manually locating small 2D material flakes under a microscope is slow and repetitive. The proposed application involved scanning a silicon wafer or similar sample in search of flakes approximately 20 x 20 micrometers in size. Because the total search area could span several centimeters, an operator would need to move through many microscope fields of view while remembering the locations of promising flakes. This manual process was inefficient and made it difficult to maintain reliable position records.

Our idea was to automate the search by moving systematically across the sample, capturing microscope images, detecting possible flakes, and saving the corresponding X/Y locations for later review.

### Proposed system

The proposed system combined an electronic microscope or microscope camera with a motorized two-axis positioning mechanism. Two stepper motors would mechanically interface with the microscope's X- and Y-axis adjustment knobs. The controller would execute a predefined scanning pattern so that the microscope could move automatically between different regions of the sample.

![Two-axis microscope positioning stage](../assets/week01/two-axis-microscope-stage.png)

*Figure 1. Early mechanical concept for the motorized two-axis microscope positioning system.*

At each location, a camera would capture the microscope image. A K230-based vision system would process the image and determine whether a potential 2D material flake was present. If a candidate was detected, the system would save the image and its X/Y coordinates to an SD card. An LCD would display the processed microscope image and detection result for real-time monitoring.

### Problems identified and decision to discontinue the idea

After reviewing the architecture, we identified a major weakness: the most important function - visual detection of the material flakes - depended heavily on a K230 development board and its existing vision capabilities. The custom work was concentrated around moving the microscope and connecting user-interface components, while the central image-processing function would largely rely on a commercial development platform. We were concerned that the project would not demonstrate enough original hardware and system design in its core technical contribution.

The team situation also changed when one member dropped the course. We began looking for another team member and reconsidering the project direction. Together with our concern about overreliance on the K230 development board, this led us to abandon the automated microscope idea and develop a different project proposal.

### Outcome and next step

This proposal was not carried forward into the final project. Its main value was that it helped us recognize the need to select a project in which the central engineering function was designed and integrated by the team, rather than being delegated primarily to an existing development board. The next step was to redefine the project around a more appropriate hardware contribution and a scope that could be completed by the remaining team members.

**To confirm later:** the exact date of the team member's withdrawal, my specific contribution to preparing the initial post, and the date on which the team formally abandoned this proposal.

