Python tool to read the option byte with the help of st-flash

Similar to 
```
STM32_Programmer_CLI -c port=SWD mode=UR -ob displ
```

The following command will change the option bit nBOOT_SEL to 0:

```
./STM32_Programmer_CLI -c port=SWD mode=UR -ob nBOOT_SEL=0 -ob displ
```

