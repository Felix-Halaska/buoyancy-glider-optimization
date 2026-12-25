# Underwater Glider Control Optimization
> Felix Halaska and Ivy Mahncke

## Project Overview

    In this project, we implement and optimize a model for a Slocum underwater buoyancy glider, which is an autonomous 
    underwater vehicle used to collect environmental data. It functions by controlling its buoyancy through inflating 
    and deflating a fluid sac and changing its mass distribution by translating a moving mass along its principal axis. 
    Our goal was to find the optimal configuration of these two control inputs to achieve a steady-state dive with the 
    maximum forward velocity, allowing faster transits and data collection. The main sections of this project were:

    ![Diagram of an underwater glider with several mechanical features for state control.](images/glider_model.png)

### 1. Implementation of the Simplified Graver Model
    
    In his 2005 PhD thesis, J. G. Graver presents dynamic models for multiple underwater buoyancy glides. We implemented his steady-state simplified Slocum model, simplifying the mass distribution and constraining the glider to 3 degrees of freedom describing equilibrium motion on a flat plane. In the process of implementing the model, we used optimization to fit constants describing the location of the moving mass to glide data included with the thesis.

## 2. Model Validation and Varification

    We used glide data included in Graver's thesis to validate our model and verify that it could produce reasonable steady glide states

## 3. Optimization of the Simplified Graver Model for Horizontal Velocity

## How to Use

## File Structure

