# Learning and Optimizing the Efficacy of Spatio-Temporal Task Allocation under Temporal and Resource Constraints

This repository contains codes for **Learning and Optimizing the Efficacy of Spatio-Temporal Task Allocation under Temporal and Resource Constraints**. 


[//]: # ([![ci]&#40;https://github.com/amessing/grstapse/actions/workflows/ci.yml/badge.svg&#41;]&#40;https://github.com/amessing/grstapse/actions/workflows/ci.yml&#41;)

[//]: # ([![codecov]&#40;https://codecov.io/gh/amessing/grstapse/branch/master/graph/badge.svg&#41;]&#40;https://codecov.io/gh/amessing/grstapse&#41;)

## Description

This repository contains the source codes for 

## Dependencies

**Note: We list all the dependencies down below to recognize the libraries that we use; however, all development should
be done in the docker container. Any issues from trying to create a local environment will not be a priority.**

## Setup 
Within all implementations done in a docker, we aim to support further extensions of this work and benchmarking of MRTA methods. 

More details on the way!

#### Gurobi

We use [Gurobi](https://www.gurobi.com/) to solve Mixed Integer Linear Programming problems. In order to use this with
the docker, you will need to get a Web
License ([click here](https://www.gurobi.com/academia/academic-program-and-licenses/)) and then put the
associated ```gurobi.lic``` file in ```docker/gurobi```. 
You are responsible for your own gurobi license.


# Citations

### [Q-ITAGS: Quality-Optimized Spatio-Temporal Heterogeneous Task Allocation with a Time Budget](https://arxiv.org/abs/2404.07902)

```
Liu, J., Neville, G., Chernova, S., & Ravichandar, H. (2024, December). Q-ITAGS: Quality-Optimized Spatio-Temporal Heterogeneous Task Allocation with a Time Budget. 
In International Symposium of Robotics Research 2024. 
```

### [Forward Chaining Hierarchical Partial-Order Planning](http://robotics.cs.rutgers.edu/wafr2020/wp-content/uploads/sites/7/2020/05/WAFR_2020_FV_43.pdf)

```
Messing, A., & Hutchinson, S. (2020, June). Forward chaining hierarchical partial-order planning. 
In International Workshop on the Algorithmic Foundations of Robotics (pp. 364-380). Springer, Cham.
```

### [Incremental Task Allocation Graph Search]()

```
Neville, G., Messing, A., Ravichandar, H., Hutchinson, S., & Chernova, S. (2021, August). 
An interleaved approach to trait-based task allocation and scheduling. In 2021 IEEE/RSJ 
International Conference on Intelligent Robots and Systems (IROS) (pp. 1507-1514). IEEE.
```

### [Graphically Recursive Simultaneous Task Allocation, Planning, and Scheduling]()

```
Messing, A., Neville, G., Chernova, S., Hutchinson, S., & Ravichandar, H. (2021). 
GRSTAPS: Graphically Recursive Simultaneous Task Allocation, Planning, and Scheduling. 
The International Journal of Robotics Research.
```

# Licensing
See [LICENSE](LICENSE)

