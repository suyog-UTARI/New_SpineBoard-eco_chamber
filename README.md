# New_SpineBoard
 Author: Suyog Neupane
Legacy code: Yixin
New_SpineBoardv3 -- Does everything same as SpineBoard_Pressure_Condition3_v1
		 1) Set pressure to 2.5kpa
		 2) Set Pressure to given
		 3) continue to mantain and also can change value and use redistribute pressure function using 'R'
		 4) It's for new spine board made in last week of October by Yixin

New_SpineBoardv4 ; Does maintaining function diffirent
		   Just vaccum for 3 sec and just pressure for 3 sec

New_SpineBoardv5 : Fixed some bug of v4 and it just vaccum for 1 sec and just pressure for 1 sec in mainrtaining part.

New_SpineBoardv6 : Added new algorithm to prioritize bigger pressure difference.
		   Switches back to normal maintaining as v5 when pressure difference is less 
           
v7 				 : Has 5 channels operating (Before was just 4)

Eco-chamber -- 1 channel operating, maintains pressure, reads vaccum data
				v2 -Reads data real time and real time vac2 value to maintain pressure. Also reads data when experiment is paused.