/*
 * Copyright (C) 2019      Kai Ludwig, DG4KLU
 * Copyright (C) 2019-2025 Roger Clark, VK3KYY / G4KYF
 *
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer
 *    in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * 4. Use of this source code or binary releases for commercial purposes is strictly forbidden. This includes, without limitation,
 *    incorporation in a commercial product or incorporation into a product or project which allows commercial use.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
 * USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */
#include "main.h"
#include "interfaces/i2s.h"

volatile bool g_TX_SAI_in_use = false;
volatile bool isSending = false;
volatile bool isReceiving = false;

volatile bool stopOnNextI2SDMAInterrupt = false;

uint16_t i2s_Tx_Buffer[NUM_I2S_BUFFERS][2][WAV_BUFFER_SIZE];
uint16_t i2s_Rx_Buffer[NUM_I2S_BUFFERS][2][WAV_BUFFER_SIZE];

static void clearI2SBuffersAndFlags(void)
{
	memset(i2s_Tx_Buffer, 0x00, (NUM_I2S_BUFFERS * 2 * (WAV_BUFFER_SIZE * sizeof(uint16_t))));
	memset(i2s_Rx_Buffer, 0x00, (NUM_I2S_BUFFERS * 2 * (WAV_BUFFER_SIZE * sizeof(uint16_t))));
	stopOnNextI2SDMAInterrupt = false;
	isSending = false;
	isReceiving = false;
	 HAL_I2S_DMAStop(&hi2s3);
	 __HAL_I2SEXT_FLUSH_RX_DR(&hi2s3);
	g_TX_SAI_in_use = false;
	soundInit();
}

void HAL_I2SEx_TxRxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
{
	if (!stopOnNextI2SDMAInterrupt)
	{
		if (isSending)
		{
			g_TX_SAI_in_use = soundRefillData(0);
		}
		else if(isReceiving)
		{
			soundReceiveRefillData(0);
		}
	}
	else
	{
		clearI2SBuffersAndFlags();
	}
}

void HAL_I2SEx_TxRxCpltCallback(I2S_HandleTypeDef *hi2s)
{
	if (!stopOnNextI2SDMAInterrupt)
	{
		if (isSending)
		{
			g_TX_SAI_in_use = soundRefillData(1);
		}
		else if(isReceiving)
		{
			soundReceiveRefillData(1);
		}
	}
	else
	{
		clearI2SBuffersAndFlags();
	}
}

void I2SStartDMA(uint16_t *txbuff, uint16_t *rxbuff, size_t bufferLen)
{
	// Need to wait for WS line has just toggled from logic low to high
	while(!HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15));
	while(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15));
	while(!HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15));
	stopOnNextI2SDMAInterrupt = false;
	HAL_I2SEx_TransmitReceive_DMA(&hi2s3, txbuff, rxbuff, bufferLen);
}

#if defined(ENABLE_C4FM_TX_BENCH)
static bool stopMicDma(DMA_HandleTypeDef *dma)
{
	if (dma == NULL) return false;
	if (dma->State == HAL_DMA_STATE_BUSY && HAL_DMA_Abort(dma) != HAL_OK) return false;
	return (dma->Instance->CR & DMA_SxCR_EN) == 0U;
}

void I2SC4fmMicSealCapture(void)
{
	/* Called at PTT release by TIM14. Let any DMA callback that already
	 * began finish publishing its completed block, but reject later ones.
	 * DMA itself is stopped in the application task after PA is off. */
	isReceiving = false;
}

bool I2SC4fmMicStop(void)
{
	/* Do not wait for the next WS edge. Both PA gates are off here. */
	taskENTER_CRITICAL();
	isSending = false;
	isReceiving = false;
	stopOnNextI2SDMAInterrupt = false;
	g_TX_SAI_in_use = false;
	CLEAR_BIT(hi2s3.Instance->CR2, SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
	CLEAR_BIT(I2SxEXT(hi2s3.Instance)->CR2, SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
	__HAL_I2S_DISABLE(&hi2s3);
	__HAL_I2SEXT_DISABLE(&hi2s3);
	taskEXIT_CRITICAL();
	bool rx = stopMicDma(hi2s3.hdmarx);
	bool tx = stopMicDma(hi2s3.hdmatx);
	if (!rx || !tx) return false;
	__HAL_I2S_CLEAR_OVRFLAG(&hi2s3);
	__HAL_I2SEXT_FLUSH_RX_DR(&hi2s3);
	hi2s3.State = HAL_I2S_STATE_READY;
	hi2s3.Lock = HAL_UNLOCKED;
	soundInit();
	return true;
}

bool I2SC4fmMicStart(void)
{
	if (!I2SC4fmMicStop()) return false;
	memset(i2s_Tx_Buffer, 0, sizeof(i2s_Tx_Buffer));
	uint32_t start = HAL_GetTick();
	for (unsigned edge = 0; edge < 3U; ++edge)
	{
		GPIO_PinState level = edge == 1U ? GPIO_PIN_RESET : GPIO_PIN_SET;
		while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) != level)
		{
			if (HAL_GetTick() - start >= 4U) return false;
		}
	}
	isReceiving = true;
	/* This HAL ignores both HAL_DMA_Start_IT() results. Check the circular
	 * streams themselves; the TX controller still waits for actual RX PCM. */
	if (HAL_I2SEx_TransmitReceive_DMA(&hi2s3, (uint16_t *)i2s_Tx_Buffer,
			(uint16_t *)i2s_Rx_Buffer, NUM_I2S_BUFFERS * 2U * WAV_BUFFER_SIZE) != HAL_OK ||
			(hi2s3.hdmarx->Instance->CR & DMA_SxCR_EN) == 0U ||
			(hi2s3.hdmatx->Instance->CR & DMA_SxCR_EN) == 0U)
	{
		(void)I2SC4fmMicStop();
		return false;
	}
	return true;
}
#endif

void I2SReset(void)
{

}

void I2STerminateTransfers(void)
{
	stopOnNextI2SDMAInterrupt = true;
}

void init_I2S(void)
{

}
