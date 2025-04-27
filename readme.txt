In the third node we decided to skip the computations (and so the publication of new messages on the sector_times topic) if the GPS was down, instead of publishing the same old one;
also, the times that we use as thresholds to switch from one sector to the other are obtained with the "get_times" node (which is it's only objective);
the start of the third sector might be a little early, we are aware that this is due to an error in the selected coordinates;

For rviz, to create the trajectory of the vehicle tf we decided to keep all the arrows from start to finish, although this means having less clear turns;

