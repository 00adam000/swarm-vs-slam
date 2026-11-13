# constants so code can write PheromoneDeposit.Target instead of a bare 1 when robot(s) succeed
uint8 EXPLORED=0
uint8 TARGET=1

#when, and in which frame, the deposit was made
std_msgs/Header header
#which robot made it
string robot_id
#which trail (one of the constants above)
uint8 trail_type
#The robots own pose estimate, never ground truth.
float64 x
float64 y
#how much scent
float32 amount
