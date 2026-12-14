#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "lib_flash_sst39lf800a.h"


unsigned int flash_wait_flash_ready ( unsigned int *address, unsigned int data )
{
    long int i = 0 ;

    while (( *address != data ) && ( i++ < DELAY_ERASE )) ;

    if( i < DELAY_ERASE )
      { return ( TRUE ) ;}
    else
      { return ( FALSE ) ;}
}

unsigned int flash_sst39_check_sector_erased ( unsigned int iNum )
{
    long int    i ;
    flash_word  read_data ;
	long int    False_count=0;
	unsigned long sector_addr;
	
	sector_addr = FLASH_BASE + (unsigned long int)iNum*SECTOR_SIZE;

    for( i = 0 ; i < SECTOR_SIZE ; i ++ )
       {
         if(( read_data = *((unsigned long int *)(sector_addr + i))) != (unsigned int)0xFFFF )
           { False_count++;}
       }

	if (False_count>0)
            return ( FALSE ) ;
	else
		    return ( TRUE ) ;
}

unsigned int flash_sst39_sector_flash_erased (unsigned int iNum)
{
    unsigned int j=1;
    unsigned long int i;
	unsigned long int sector_addr;
    
	for(i=0;i<5;i++)
	{
     	sector_addr=FLASH_BASE + (unsigned long int)iNum*SECTOR_SIZE + i;

     	*((unsigned int*)(FLASH_BASE + FLASH_SEQ_ADD1)) = FLASH_CODE1;
     	*((unsigned int*)(FLASH_BASE + FLASH_SEQ_ADD2)) = FLASH_CODE2;
     	*((unsigned int*)(FLASH_BASE + FLASH_SEQ_ADD1)) = ERASE_CODE1;
     	*((unsigned int*)(FLASH_BASE + FLASH_SEQ_ADD1)) = FLASH_CODE1;
     	*((unsigned int*)(FLASH_BASE + FLASH_SEQ_ADD2)) = FLASH_CODE2;
     	*((unsigned int*)sector_addr) = ERASE_SECTOR_CODE2 ;

        if( flash_wait_flash_ready((unsigned int *)sector_addr,0xFFFF )==FALSE)
       	{j=0;}
    }
	return (j) ;
}

unsigned int flash_sst39_write(unsigned int iSectorNum,unsigned int iNum,unsigned int data)
{
	unsigned long int sector_addr;
	sector_addr = FLASH_BASE +(unsigned long int )iSectorNum*SECTOR_SIZE+ iNum;

    *((unsigned int *)(FLASH_BASE + FLASH_SEQ_ADD1)) = FLASH_CODE1 ;
    *((unsigned int *)(FLASH_BASE + FLASH_SEQ_ADD2)) = FLASH_CODE2 ;
    *((unsigned int *)(FLASH_BASE + FLASH_SEQ_ADD1)) = WRITE_CODE ;
    *((unsigned int *)(sector_addr)) = data ;

    if( flash_wait_flash_ready((unsigned int *)sector_addr,0xFFFF )==FALSE)
   	{ 
   		return ( FALSE ) ;
   	}
	else
	{
		return ( TRUE ) ;
	}
}

unsigned int flash_sst39_read(unsigned int iSectorNum,unsigned int iNum)
{
	unsigned long int sector_addr;
	sector_addr = FLASH_BASE +(unsigned long int )iSectorNum*SECTOR_SIZE;
	return (*(unsigned int *)(sector_addr + iNum));
}


//=========================================================================================================
// No more.
//=========================================================================================================
