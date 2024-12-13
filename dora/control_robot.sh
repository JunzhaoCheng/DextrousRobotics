#! /bin/bash

plink ocrtoc@phri-Inspiron-7577 -pw easybot "{ echo "$1";echo "quit";} | nc 192.168.1.100 29999"
