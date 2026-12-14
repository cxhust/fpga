//* File Name           : lib_flash_at49bv802a.h
//* Object              : Flash AT49BV Prototyping File
//*                             AT49BV802A
//* 1.0 02/11/00 JPP    : Creation
//*----------------------------------------------------------------------------

#ifndef lib_flash_sst39_h
#define lib_flash_sst39_h

//* --------------------------- include file ----------------------------------

/*---------------------------  Constants definition -------------------------*/

typedef volatile unsigned short flash_word ;

/* Include Standard c Libraries to allow stand alone compiling and operation */
#define TRUE    1
#define FALSE   0

/*Flash type*/
/*
#define ATMEL_MANUFACTURED          0x001F
#define FLASH_AT49BV_UNKNOW         0xFFFF
#define FLASH_AT49BV802A            0x00C1
#define FLASH_AT49BV802AT           0x00C3
*/

#define SST_MANUFACTURER            0x00BF
#define FLASH_SST39LF_UNKNOW        0xFFFF
#define FLASH_SST39LF800A           0x2781


#define FLASH_BASE 			0x000200000
/* Loop count for delay after sequence */
#define DELAY_ERASE         50000

/* Trials Number to erase a sector */
#define NB_TRIAL_ERASE              10

/* Define Flash Codes */
#define FLASH_SEQ_ADD1              (0x5555)
#define FLASH_SEQ_ADD2              (0x2AAA)

#define FLASH_CODE1                 ((flash_word)(0xAA))
#define FLASH_CODE2                 ((flash_word)(0x55))
#define ID_IN_CODE                  ((flash_word)(0x90))
#define ID_OUT_CODE                 ((flash_word)(0xF0))
#define WRITE_CODE                  ((flash_word)(0xA0))
#define ERASE_CODE1                 ((flash_word)(0x80))
#define ERASE_SECTOR_CODE2          ((flash_word)(0x30))
#define ERASE_BLOCK_CODE2           ((flash_word)(0x50))
#define ERASE_CHIP_CODE2            ((flash_word)(0x10))

#define FLASH_SIZE 	     (512 * 1024)
#define SECTOR_SIZE 	 (2 * 1024)
#define BLOCK_SIZE 	     (32 * 1024)
#define SECTOR_NUM 	     (512 / 2)
#define BLOCK_NUM 	     (512 / 32)

/*---------------------------  Structure definition -------------------------*/

typedef struct flash_sector_info {
	unsigned long base, size;
}FlashSectorInfo;
#define NB_FLASH_SUPPORTED 2


/*---------------------------  Function Prototyping -------------------------*/
unsigned int flash_wait_flash_ready ( unsigned int *address, unsigned int data );
unsigned int flash_sst39_check_sector_erased ( unsigned int iNum);
unsigned int flash_sst39_sector_flash_erased (unsigned int iNum);
unsigned int flash_sst39_write(unsigned int iSectorNum,unsigned int iNum,unsigned int data);
unsigned int flash_sst39_read(unsigned int iSectorNum,unsigned int iNum);

#pragma CODE_SECTION(flash_wait_flash_ready, "ramfuncs");
#pragma CODE_SECTION(flash_sst39_check_sector_erased, "ramfuncs");
#pragma CODE_SECTION(flash_sst39_sector_flash_erased, "ramfuncs");
#pragma CODE_SECTION(flash_sst39_write, "ramfuncs");
#pragma CODE_SECTION(flash_sst39_read, "ramfuncs");


#endif  /* lib_flash_sst39_h */
